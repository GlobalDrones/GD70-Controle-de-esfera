"""Gravador assíncrono de vídeo CRU (RAW) das câmeras na Raspberry Pi 5.

Grava apenas a entrada bruta das câmeras (antes de redimensionamento,
retificação, binarização ou qualquer overlay/HUD) em arquivos separados
sincronizados quadro a quadro:
  - cam0_raw.avi (câmera esquerda / única em mono)
  - cam1_raw.avi (câmera direita, quando em modo estéreo)
  - frames.csv   (timestamp + telemetria básica sincronizada por frame)
  - meta.json    (metadados da sessão: resolução, codec, frames, duração)

Usa fila limitada e thread dedicada de disco para nunca travar o loop de
visão/controle em tempo real, codec MJPG em container AVI (resistente a
queda súbita de bateria em campo) e proteção automática de espaço em disco.
"""

from __future__ import annotations

import csv
import json
import os
import queue
import shutil
import threading
import time
from datetime import datetime

try:
    import cv2
    _HAS_CV2 = True
except ImportError:
    cv2 = None
    _HAS_CV2 = False


DEFAULT_MIN_FREE_MB = 500.0
DEFAULT_RECORDINGS_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "gravacoes"
)


class RawCameraRecorder:
    """Grava frames crus (mono ou estéreo) em background sem bloquear a visão."""

    def __init__(
        self,
        base_dir: str | None = None,
        nominal_fps: float = 20.0,
        queue_size: int = 32,
        min_free_mb: float = DEFAULT_MIN_FREE_MB,
    ):
        self.base_dir = base_dir or os.environ.get("ESFERA_REC_DIR") or DEFAULT_RECORDINGS_DIR
        self.nominal_fps = max(1.0, float(nominal_fps))
        self.queue_size = max(4, int(queue_size))
        self.min_free_mb = float(min_free_mb)

        self._lock = threading.Lock()
        self._recording = False
        self._queue: queue.Queue | None = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        # Estado da sessão atual / última sessão
        self._session_name = ""
        self._session_dir = ""
        self._mode = "stereo"
        self._codec = "MJPG"
        self._started_mono = 0.0
        self._started_iso = ""
        self._frames_written = 0
        self._frames_dropped = 0
        self._res_cam0 = None
        self._res_cam1 = None
        self._files: list[str] = []
        self._last_error = ""
        self._last_size_bytes = 0
        self._last_duration_s = 0.0

    @property
    def is_recording(self) -> bool:
        with self._lock:
            return self._recording

    def _free_space_mb(self) -> float:
        try:
            target = self.base_dir if os.path.exists(self.base_dir) else os.path.dirname(self.base_dir) or "."
            usage = shutil.disk_usage(target)
            return float(usage.free) / (1024.0 * 1024.0)
        except Exception:
            return 99999.0

    def _session_size_bytes(self) -> int:
        sdir = self._session_dir
        if not sdir or not os.path.isdir(sdir):
            return self._last_size_bytes
        total = 0
        try:
            for name in os.listdir(sdir):
                fp = os.path.join(sdir, name)
                if os.path.isfile(fp):
                    total += os.path.getsize(fp)
        except Exception:
            pass
        return total

    def start(self, label: str = "") -> dict:
        if not _HAS_CV2:
            with self._lock:
                self._last_error = "OpenCV (cv2) indisponível para gravação de vídeo."
            return self.get_status()

        with self._lock:
            if self._recording:
                return self._status_locked()

            free_mb = self._free_space_mb()
            if free_mb < self.min_free_mb:
                self._last_error = (
                    f"Espaço livre insuficiente ({free_mb:.0f} MB < {self.min_free_mb:.0f} MB)."
                )
                return self._status_locked()

            os.makedirs(self.base_dir, exist_ok=True)
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            suffix = "".join(c for c in label if c.isalnum() or c in "-_")[:24]
            session_name = f"rec_{ts}_{suffix}" if suffix else f"rec_{ts}"
            session_dir = os.path.join(self.base_dir, session_name)
            os.makedirs(session_dir, exist_ok=True)

            self._session_name = session_name
            self._session_dir = session_dir
            self._mode = "pending"
            self._started_mono = time.monotonic()
            self._started_iso = datetime.now().isoformat(timespec="seconds")
            self._frames_written = 0
            self._frames_dropped = 0
            self._res_cam0 = None
            self._res_cam1 = None
            self._files = []
            self._last_error = ""
            self._last_size_bytes = 0

            self._queue = queue.Queue(maxsize=self.queue_size)
            self._stop_event.clear()
            self._recording = True
            self._thread = threading.Thread(
                target=self._writer_loop,
                args=(session_dir, self._queue, self._stop_event),
                daemon=True,
                name="raw-recorder-io",
            )
            self._thread.start()
            print(f"[REC] Gravação RAW iniciada em: {session_dir}")
            return self._status_locked()

    def stop(self) -> dict:
        thread = None
        with self._lock:
            if not self._recording:
                return self._status_locked()
            self._recording = False
            self._stop_event.set()
            q = self._queue
            thread = self._thread
            self._thread = None

        if q is not None:
            try:
                q.put_nowait(None)
            except queue.Full:
                pass

        if thread is not None and thread.is_alive():
            thread.join(timeout=4.0)

        with self._lock:
            self._last_size_bytes = self._session_size_bytes()
            dur = max(0.0, time.monotonic() - self._started_mono) if self._started_mono > 0 else 0.0
            self._last_duration_s = dur
            print(
                f"[REC] Gravação RAW finalizada: {self._session_name} "
                f"({self._frames_written} frames, {dur:.1f}s, "
                f"{self._last_size_bytes / (1024*1024):.1f} MB, drop={self._frames_dropped})"
            )
            return self._status_locked()

    def toggle(self) -> dict:
        if self.is_recording:
            return self.stop()
        return self.start()

    def submit(self, frame0, frame1=None, telemetry: dict | None = None) -> None:
        """Enfileira cópia dos frames crus sem bloquear a thread de visão."""
        if frame0 is None and frame1 is None:
            return
        with self._lock:
            if not self._recording or self._queue is None:
                return
            q = self._queue

        ts_rel = time.monotonic() - self._started_mono
        c0 = frame0.copy() if frame0 is not None else None
        c1 = frame1.copy() if frame1 is not None else None
        tel_snap = dict(telemetry) if telemetry else None

        try:
            q.put_nowait((ts_rel, c0, c1, tel_snap))
        except queue.Full:
            with self._lock:
                self._frames_dropped += 1

    def _open_writer(self, path_no_ext: str, size_wh: tuple[int, int]):
        """Abre VideoWriter priorizando MJPG em AVI (rápido e seguro contra queda de energia)."""
        for codec, ext in (("MJPG", ".avi"), ("mp4v", ".mp4")):
            full_path = path_no_ext + ext
            fourcc = cv2.VideoWriter_fourcc(*codec)
            writer = cv2.VideoWriter(full_path, fourcc, self.nominal_fps, size_wh)
            if writer is not None and writer.isOpened():
                return writer, os.path.basename(full_path), codec
            if writer is not None:
                writer.release()
        raise RuntimeError(f"Não foi possível abrir VideoWriter para {path_no_ext}")

    def _writer_loop(self, session_dir: str, q: queue.Queue, stop_ev: threading.Event) -> None:
        w0 = None
        w1 = None
        csv_file = None
        csv_writer = None
        files_created: list[str] = []
        codec_used = "MJPG"
        res0 = None
        res1 = None
        frame_idx = 0
        last_disk_check = time.monotonic()

        try:
            csv_path = os.path.join(session_dir, "frames.csv")
            csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            csv_writer = csv.writer(csv_file)
            csv_writer.writerow([
                "frame_idx", "t_rel_s", "yaw", "bearing", "D",
                "sx", "sy", "rate_z", "yaw_ativo", "swing_ativo",
            ])
            files_created.append("frames.csv")

            while True:
                try:
                    item = q.get(timeout=0.2)
                except queue.Empty:
                    if stop_ev.is_set():
                        break
                    continue

                if item is None:
                    break

                ts_rel, f0, f1, tel = item

                # Garante 3 canais BGR caso alguma câmera entregue grayscale
                if f0 is not None and f0.ndim == 2:
                    f0 = cv2.cvtColor(f0, cv2.COLOR_GRAY2BGR)
                if f1 is not None and f1.ndim == 2:
                    f1 = cv2.cvtColor(f1, cv2.COLOR_GRAY2BGR)

                if f0 is not None and w0 is None:
                    res0 = (int(f0.shape[1]), int(f0.shape[0]))
                    w0, fname0, codec_used = self._open_writer(
                        os.path.join(session_dir, "cam0_raw"), res0
                    )
                    files_created.append(fname0)

                if f1 is not None and w1 is None:
                    res1 = (int(f1.shape[1]), int(f1.shape[0]))
                    w1, fname1, codec_used = self._open_writer(
                        os.path.join(session_dir, "cam1_raw"), res1
                    )
                    files_created.append(fname1)

                if w0 is not None and f0 is not None:
                    if (f0.shape[1], f0.shape[0]) != res0:
                        f0 = cv2.resize(f0, res0, interpolation=cv2.INTER_LINEAR)
                    w0.write(f0)

                if w1 is not None and f1 is not None:
                    if (f1.shape[1], f1.shape[0]) != res1:
                        f1 = cv2.resize(f1, res1, interpolation=cv2.INTER_LINEAR)
                    w1.write(f1)

                if csv_writer is not None:
                    t = tel or {}
                    csv_writer.writerow([
                        frame_idx,
                        f"{ts_rel:.4f}",
                        f"{float(t.get('yaw', 0.0)):.2f}",
                        f"{float(t.get('bearing', 0.0)):.2f}",
                        f"{float(t.get('D', -1.0)):.3f}",
                        f"{float(t.get('sx', 0.0)):.2f}",
                        f"{float(t.get('sy', 0.0)):.2f}",
                        f"{float(t.get('rate_z', 0.0)):.2f}",
                        int(t.get("yaw_ativo", 0)),
                        int(t.get("swing_ativo", 0)),
                    ])
                    if frame_idx % 30 == 0:
                        csv_file.flush()

                frame_idx += 1
                with self._lock:
                    self._frames_written = frame_idx
                    self._res_cam0 = res0
                    self._res_cam1 = res1
                    self._codec = codec_used
                    self._files = list(files_created)
                    self._mode = "stereo" if (w0 is not None and w1 is not None) else "mono"

                # Verificação periódica de espaço livre em disco (a cada 5 s)
                now_m = time.monotonic()
                if (now_m - last_disk_check) >= 5.0:
                    last_disk_check = now_m
                    free_mb = self._free_space_mb()
                    if free_mb < self.min_free_mb:
                        with self._lock:
                            self._last_error = (
                                f"Gravação interrompida: espaço livre baixo ({free_mb:.0f} MB)."
                            )
                            self._recording = False
                        stop_ev.set()
                        break

        except Exception as exc:
            with self._lock:
                self._last_error = f"Erro na gravação RAW: {exc}"
                self._recording = False
            print(f"[REC] ERRO: {exc}")
        finally:
            if w0 is not None:
                w0.release()
            if w1 is not None:
                w1.release()
            if csv_file is not None:
                try:
                    csv_file.flush()
                    csv_file.close()
                except Exception:
                    pass

            dur_s = max(0.0, time.monotonic() - self._started_mono) if self._started_mono > 0 else 0.0
            eff_fps = (frame_idx / dur_s) if dur_s > 0.1 else 0.0
            meta = {
                "session": self._session_name,
                "started_at": self._started_iso,
                "ended_at": datetime.now().isoformat(timespec="seconds"),
                "mode": "stereo" if (res0 is not None and res1 is not None) else "mono",
                "codec": codec_used,
                "fps_nominal": self.nominal_fps,
                "fps_effective": round(eff_fps, 2),
                "resolution_cam0": list(res0) if res0 else None,
                "resolution_cam1": list(res1) if res1 else None,
                "frames": frame_idx,
                "dropped": self._frames_dropped,
                "duration_s": round(dur_s, 2),
                "files": files_created,
            }
            try:
                with open(os.path.join(session_dir, "meta.json"), "w", encoding="utf-8") as mf:
                    json.dump(meta, mf, indent=2, ensure_ascii=False)
            except Exception:
                pass

    def _status_locked(self) -> dict:
        dur_s = (
            max(0.0, time.monotonic() - self._started_mono)
            if self._recording and self._started_mono > 0
            else self._last_duration_s
        )
        size_b = self._session_size_bytes() if self._recording else self._last_size_bytes
        return {
            "available": _HAS_CV2,
            "recording": self._recording,
            "session": self._session_name,
            "dir": self._session_dir,
            "mode": self._mode,
            "codec": self._codec,
            "frames": self._frames_written,
            "dropped": self._frames_dropped,
            "duration_s": round(dur_s, 1),
            "size_mb": round(size_b / (1024.0 * 1024.0), 2),
            "free_gb": round(self._free_space_mb() / 1024.0, 2),
            "files": list(self._files),
            "error": self._last_error,
        }

    def get_status(self) -> dict:
        with self._lock:
            return self._status_locked()
