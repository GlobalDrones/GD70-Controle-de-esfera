"""Servidor da Bancada Virtual Completa — Esfera GD70.

Conecta:
  1. VirtualSTM32 (200 Hz física + 25 Hz TEL v3 27 campos + H0/H1/H2/HA + watchdog polia)
  2. VirtualStereoVision (malha fechada de visão estéreo, OpenCV real se instalado)
  3. Servidor HTTP/1.1 Keep-Alive + SSE + MJPEG/PNG (porta 8080) servindo os
     supervisórios REAIS (`supervisorio_esfera.html` / `supervisorio_esfera_desktop.html`)
     e o Painel da Bancada (`simulador_bancada/painel.html`)
  4. Ponte TCP (porta 9999) compatível com `python -m twin --tcp 127.0.0.1`
  5. Simulador de Rede (latência, jitter e queda de link) sobre `/api/cmd` para
     validar o watchdog da polia e a correção de HTTP/1.1 na prática!

Uso:
    python simulador_bancada/server.py
    python simulador_bancada/server.py --port 8080 --no-browser
"""

from __future__ import annotations

import argparse
import json
import os
import random
import socketserver
import sys
import threading
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

# Garante imports locais tanto rodando da raiz quanto de dentro de simulador_bancada/
_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.dirname(_HERE)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)

from sim_stm32 import VirtualSTM32  # noqa: E402
from sim_vision import VirtualStereoVision  # noqa: E402


class _ThreadedTCP(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class _ThreadedHTTP(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class BenchHub:
    """Núcleo que interliga VirtualSTM32, VirtualStereoVision, HTTP/SSE/Video e TCP."""

    def __init__(self, http_port: int = 8080, tcp_port: int = 9999):
        self.http_port = http_port
        self.tcp_port = tcp_port

        self._tcp_clients = set()
        self._tcp_lock = threading.Lock()
        self._sse_clients = []
        self._sse_lock = threading.Lock()

        self.last_line = ""
        self.last_frame: bytes | None = None
        self._frame_lock = threading.Lock()
        self._frame_id = 0

        # Simulação de condições de rede em /api/cmd (teste do watchdog da polia!)
        self.net_lock = threading.Lock()
        self.net_latency_ms = 0.0
        self.net_jitter_ms = 0.0
        self.net_drop_link = False
        self.net_cmds_ok = 0
        self.net_cmds_dropped = 0
        self.net_last_delay_ms = 0.0

        self.stm = VirtualSTM32(on_tx_line=self.broadcast)
        self.vision = VirtualStereoVision(
            get_sphere_state=self.stm.get_debug_state,
            on_vision_cmd=lambda line: self.stm.handle_command(line, source="VISAO"),
            on_frame=self.update_frame,
        )

        self._tcp_server = None
        self._http_server = None

    def update_frame(self, frame_bytes: bytes) -> None:
        if not frame_bytes:
            return
        with self._frame_lock:
            self.last_frame = frame_bytes
            self._frame_id += 1

    def broadcast(self, line: str) -> None:
        if not line:
            return
        self.last_line = line

        # TCP (:9999)
        data = (line + "\n").encode("ascii", errors="replace")
        with self._tcp_lock:
            dead_tcp = []
            for sock in self._tcp_clients:
                try:
                    sock.sendall(data)
                except OSError:
                    dead_tcp.append(sock)
            for sock in dead_tcp:
                self._tcp_clients.discard(sock)

        # SSE (:8080/api/stream)
        sse_data = f"data: {line}\n\n".encode("utf-8", errors="replace")
        with self._sse_lock:
            dead_sse = []
            for wfile in self._sse_clients:
                try:
                    wfile.write(sse_data)
                    wfile.flush()
                except Exception:
                    dead_sse.append(wfile)
            for wfile in dead_sse:
                self._sse_clients.remove(wfile)

    def handle_http_cmd(self, cmd: str) -> tuple[bool, bool, float]:
        """Encaminha comando HTTP ao STM aplicando latência/jitter/queda configurados."""
        with self.net_lock:
            drop = self.net_drop_link
            lat = self.net_latency_ms
            jit = self.net_jitter_ms

        if drop:
            with self.net_lock:
                self.net_cmds_dropped += 1
            return False, True, 0.0

        delay_ms = max(0.0, lat + random.uniform(0.0, jit))
        if delay_ms > 1.0:
            time.sleep(delay_ms / 1000.0)

        self.stm.handle_command(cmd, source="HTTP")
        with self.net_lock:
            self.net_cmds_ok += 1
            self.net_last_delay_ms = delay_ms
        return True, False, delay_ms

    def get_full_state(self) -> dict:
        with self.net_lock:
            net = {
                "latency_ms": round(self.net_latency_ms, 1),
                "jitter_ms": round(self.net_jitter_ms, 1),
                "drop_link": self.net_drop_link,
                "cmds_ok": self.net_cmds_ok,
                "cmds_dropped": self.net_cmds_dropped,
                "last_delay_ms": round(self.net_last_delay_ms, 1),
            }
        return {
            "stm": self.stm.get_debug_state(),
            "vision": self.vision.get_debug_state(),
            "net": net,
            "ports": {"http": self.http_port, "tcp": self.tcp_port},
        }

    def apply_config(self, params: dict) -> dict:
        def _bool(v):
            return str(v).lower() in ("1", "true", "yes", "on")

        # Parâmetros de visão
        with self.vision._lock:
            if "cable_world_deg" in params:
                self.vision.cable_world_deg = max(-90.0, min(90.0, float(params["cable_world_deg"])))
            if "cable_dist_m" in params:
                self.vision.cable_dist_m = max(0.35, min(4.5, float(params["cable_dist_m"])))
            if "scene_mode" in params and params["scene_mode"] in ("vegetation", "asphalt", "lab", "custom"):
                if params["scene_mode"] != "custom" or self.vision.has_custom_bg:
                    self.vision.scene_mode = params["scene_mode"]
            if "shadow_enabled" in params:
                self.vision.shadow_enabled = _bool(params["shadow_enabled"])
            if "blob_enabled" in params:
                self.vision.blob_enabled = _bool(params["blob_enabled"])
            if "specular_glint" in params:
                self.vision.specular_glint = _bool(params["specular_glint"])
            if "dynamic_light" in params:
                self.vision.dynamic_light = _bool(params["dynamic_light"])
            if "motion_blur" in params:
                self.vision.motion_blur = _bool(params["motion_blur"])
            if "noise_level" in params:
                self.vision.noise_level = max(0.0, min(3.0, float(params["noise_level"])))
            if "occluded" in params:
                self.vision.occluded = _bool(params["occluded"])
            if "send_vision" in params:
                self.vision.send_vision = _bool(params["send_vision"])
            if "use_real_opencv" in params:
                self.vision.use_real_opencv = _bool(params["use_real_opencv"])

        # Parâmetros do STM32 virtual
        with self.stm._lock:
            if "watchdog_timeout_ms" in params:
                val = max(100.0, min(3000.0, float(params["watchdog_timeout_ms"])))
                self.stm.watchdog_timeout_ms = val
                self.stm._log("SIM", f"Watchdog da polia ajustado para {val:.0f} ms")
            if "v_batt_base" in params:
                self.stm.v_batt_base = max(9.6, min(12.6, float(params["v_batt_base"])))

        if "mpu_falhou" in params:
            self.stm.set_mpu_fault(_bool(params["mpu_falhou"]))

        # Parâmetros de rede
        with self.net_lock:
            if "net_latency_ms" in params:
                self.net_latency_ms = max(0.0, min(800.0, float(params["net_latency_ms"])))
            if "net_jitter_ms" in params:
                self.net_jitter_ms = max(0.0, min(800.0, float(params["net_jitter_ms"])))
            if "net_drop_link" in params:
                self.net_drop_link = _bool(params["net_drop_link"])

        return self.get_full_state()

    def apply_action(self, action: str) -> dict:
        if action == "gust_px":
            self.stm.inject_impulse(fx=+14.0, fy=0.0, duration_s=0.5)
        elif action == "gust_nx":
            self.stm.inject_impulse(fx=-14.0, fy=0.0, duration_s=0.5)
        elif action == "gust_py":
            self.stm.inject_impulse(fx=0.0, fy=+14.0, duration_s=0.5)
        elif action == "torque_pos":
            self.stm.inject_impulse(tz=+6.0, duration_s=0.45)
        elif action == "torque_neg":
            self.stm.inject_impulse(tz=-6.0, duration_s=0.45)
        elif action == "spike":
            self.vision.inject_spike(frames=2)
            self.stm._log("SIM", "Spike de disparidade (-42 px) injetado na visao!")
        elif action == "reset_trips":
            with self.stm._lock:
                self.stm.watchdog_trips = 0
                self.stm.polia_rx_count = 0
            with self.net_lock:
                self.net_cmds_ok = 0
                self.net_cmds_dropped = 0
        elif action == "reset_sim":
            self.stm.reset_all()
        return self.get_full_state()

    def start(self) -> None:
        self.stm.start()
        self.vision.start()

        hub = self

        class _TCPHandler(socketserver.BaseRequestHandler):
            def handle(self):
                with hub._tcp_lock:
                    hub._tcp_clients.add(self.request)
                try:
                    for raw in iter(lambda: self.request.recv(256), b""):
                        for piece in raw.split(b"\n"):
                            piece = piece.strip()
                            if piece:
                                hub.stm.handle_command(piece.decode("ascii", errors="replace"), source="TCP")
                except OSError:
                    pass
                finally:
                    with hub._tcp_lock:
                        hub._tcp_clients.discard(self.request)

        class _HTTPHandler(SimpleHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=_REPO_ROOT, **kwargs)

            def log_message(self, format, *args):
                pass

            def _send_json(self, obj: dict, status: int = 200) -> None:
                body = json.dumps(obj).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path

                if path == "/api/stream":
                    self.close_connection = True
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Connection", "keep-alive")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    with hub._sse_lock:
                        hub._sse_clients.append(self.wfile)
                    try:
                        while hub._http_server is not None:
                            time.sleep(0.5)
                    except Exception:
                        pass
                    finally:
                        with hub._sse_lock:
                            if self.wfile in hub._sse_clients:
                                hub._sse_clients.remove(self.wfile)
                    return

                if path == "/api/telemetria":
                    self._send_json({"line": hub.last_line, "connected": bool(hub.last_line)})
                    return

                if path == "/api/record":
                    params = parse_qs(parsed.query)
                    action = params.get("action", ["status"])[0].strip().lower()
                    label = params.get("label", [""])[0].strip()
                    self._send_json(hub.vision.handle_record_action(action, label))
                    return

                if path == "/api/cmd":
                    params = parse_qs(parsed.query)
                    cmd = params.get("c", [""])[0].strip()
                    if not cmd:
                        self._send_json({"success": False, "cmd": ""})
                        return
                    ok, dropped, delay_ms = hub.handle_http_cmd(cmd)
                    if dropped:
                        self._send_json({"success": False, "dropped": True, "cmd": cmd}, status=503)
                        return
                    self._send_json({"success": ok, "cmd": cmd, "delay_ms": round(delay_ms, 1)})
                    return

                if path in ("/api/video", "/video", "/stream.mjpg"):
                    self.close_connection = True
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    last_id = -1
                    try:
                        while hub._http_server is not None:
                            cur_id = hub._frame_id
                            frame = None
                            if cur_id != last_id:
                                with hub._frame_lock:
                                    frame = hub.last_frame
                                    last_id = cur_id
                            if frame is not None:
                                ctype = b"image/jpeg" if frame[:2] == b"\xff\xd8" else b"image/png"
                                self.wfile.write(b"--frame\r\n")
                                self.wfile.write(b"Content-Type: " + ctype + b"\r\n")
                                self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii"))
                                self.wfile.write(frame)
                                self.wfile.write(b"\r\n")
                                self.wfile.flush()
                            time.sleep(0.05)
                    except Exception:
                        pass
                    return

                if path in ("/api/snapshot", "/snapshot.jpg"):
                    with hub._frame_lock:
                        frame = hub.last_frame
                    if frame is not None:
                        ctype = "image/jpeg" if frame[:2] == b"\xff\xd8" else "image/png"
                        self.send_response(200)
                        self.send_header("Content-Type", ctype)
                        self.send_header("Content-Length", str(len(frame)))
                        self.send_header("Cache-Control", "no-store")
                        self.send_header("Access-Control-Allow-Origin", "*")
                        self.end_headers()
                        self.wfile.write(frame)
                    else:
                        self.send_error(503, "Camera frame not available yet")
                    return

                if path == "/api/sim/state":
                    self._send_json(hub.get_full_state())
                    return

                if path == "/api/sim/config":
                    qs = {k: v[0] for k, v in parse_qs(parsed.query).items()}
                    self._send_json(hub.apply_config(qs))
                    return

                if path == "/api/sim/action":
                    act = parse_qs(parsed.query).get("a", [""])[0]
                    self._send_json(hub.apply_action(act))
                    return

                if path in ("/", "/index.html"):
                    self.path = "/simulador_bancada/painel.html"

                return super().do_GET()

            def do_POST(self):
                parsed = urlparse(self.path)
                if parsed.path == "/api/sim/background":
                    try:
                        length = int(self.headers.get("Content-Length", "0"))
                    except ValueError:
                        length = 0
                    if length <= 0 or length > 15 * 1024 * 1024:
                        self._send_json({"ok": False, "error": "tamanho invalido"}, status=400)
                        return
                    raw_bytes = self.rfile.read(length)
                    ok = hub.vision.set_custom_background(raw_bytes)
                    if ok:
                        hub.stm._log("SIM", f"Foto real de fundo carregada ({len(raw_bytes) // 1024} KB)")
                    self._send_json({"ok": ok, "state": hub.get_full_state()}, status=200 if ok else 400)
                    return
                self.send_error(404, "Not found")

        if self.tcp_port:
            try:
                self._tcp_server = _ThreadedTCP(("0.0.0.0", self.tcp_port), _TCPHandler)
                threading.Thread(target=self._tcp_server.serve_forever, daemon=True, name="sim-tcp").start()
            except OSError as exc:
                print(f"[AVISO] Porta TCP {self.tcp_port} ocupada ({exc}) — seguindo apenas com HTTP.")

        self._http_server = _ThreadedHTTP(("0.0.0.0", self.http_port), _HTTPHandler)
        threading.Thread(target=self._http_server.serve_forever, daemon=True, name="sim-http").start()

    def stop(self) -> None:
        self.vision.stop()
        self.stm.stop()
        if self._http_server is not None:
            self._http_server.shutdown()
            self._http_server = None
        if self._tcp_server is not None:
            self._tcp_server.shutdown()
            self._tcp_server = None


def main() -> None:
    parser = argparse.ArgumentParser(description="Bancada Virtual Completa — Esfera GD70")
    parser.add_argument("--port", type=int, default=8080, help="Porta HTTP/SSE/MJPEG (default: 8080)")
    parser.add_argument("--tcp-port", type=int, default=9999, help="Porta TCP p/ Twin Python (default: 9999)")
    parser.add_argument("--no-browser", action="store_true", help="Não abre o navegador automaticamente")
    args = parser.parse_args()

    hub = BenchHub(http_port=args.port, tcp_port=args.tcp_port)
    hub.start()

    url = f"http://127.0.0.1:{args.port}/simulador_bancada/painel.html"
    print("=" * 68)
    print("  BANCADA VIRTUAL COMPLETA — ESFERA GD70")
    print("=" * 68)
    print(f"  Painel Completo (Supervisório + Bancada): {url}")
    print(f"  Supervisório UniRC 7 direto:              http://127.0.0.1:{args.port}/supervisorio_esfera.html")
    print(f"  Supervisório Desktop 3D direto:           http://127.0.0.1:{args.port}/supervisorio_esfera_desktop.html")
    print(f"  Stream Câmera Estéreo ao vivo:            http://127.0.0.1:{args.port}/api/video")
    print(f"  Ponte TCP (Digital Twin):                 127.0.0.1:{args.tcp_port}")
    print(f"  Motor de Visão:                           {hub.vision.engine_name}")
    print("-" * 68)
    print("  Pressione Ctrl+C para encerrar.")
    print("=" * 68)

    if not args.no_browser:
        threading.Timer(0.7, lambda: webbrowser.open(url)).start()

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n[INFO] Encerrando bancada virtual...")
        hub.stop()
        print("[OK] Encerrado.")


if __name__ == "__main__":
    main()
