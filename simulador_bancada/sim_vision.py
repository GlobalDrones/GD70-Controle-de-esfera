"""Simulador de Visão Computacional Estéreo em Malha Fechada.

Opera acoplado ao VirtualSTM32:
  - O cabo virtual no mundo tem ângulo `cable_world_deg` e distância `cable_dist_m`.
  - Conforme a esfera gira (`stm.yaw_deg`), o cabo gira na imagem das câmeras
    (`bearing_real = wrap90(cable_world_deg - sphere_yaw)`), fechando a malha!
  - Se OpenCV (`cv2`) + NumPy estiverem instalados, executa a PIPELINE REAL de
    `Raspberry/camera_and_image_manipulation.py` + `Raspberry/filtros_estatisticos.py`
    (Black-Hat, Adaptive Threshold, Distance Transform, Crista 1D, Vale Bilateral,
    30 Scanlines, MAD, Hampel + Kalman 1D e Filtro Circular).
  - Se `cv2` não estiver instalado no PC, cai automaticamente em um motor leve
    puro-Python/PNG (zlib stdlib) com Hampel + Kalman 1D + Filtro Circular reais
    e visualização estéreo ao vivo em `/api/video` — zero dependências obrigatórias!
"""

from __future__ import annotations

import math
import os
import random
import statistics
import struct
import sys
import threading
import time
import zlib
from collections import deque
from typing import Callable, Optional

# Tenta carregar NumPy + OpenCV e a pipeline real da Raspberry/
_HAS_CV2 = False
_CV2_ERR = ""
try:
    import numpy as np  # type: ignore
    import cv2  # type: ignore

    _REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    _RASP_DIR = os.path.join(_REPO_ROOT, "Raspberry")
    if _RASP_DIR not in sys.path:
        sys.path.insert(0, _RASP_DIR)

    # Evita abrir portas seriais/GPIO reais quando importar o módulo de visão
    if "serial_communication" not in sys.modules:
        import types

        _dummy_ser = types.ModuleType("serial_communication")
        _dummy_ser.telemetria_dados = {
            "yaw": 0.0, "yaw_des": 0.0, "rate_z": 0.0,
            "pwm_bf": 1500, "pwm_as": 1500, "pwm_tr": 1500,
            "erro": 0.0, "theta": 0.0, "sx": 0.0, "sy": 0.0,
            "bearing": 0.0, "D": -1.0, "L": 5.0,
            "swing_ativo": 0, "yaw_ativo": 0, "v_batt": 12.4, "i_batt": 0.5,
        }
        sys.modules["serial_communication"] = _dummy_ser

    import camera_and_image_manipulation as _rasp_cv  # type: ignore
    _HAS_CV2 = True
except Exception as exc:
    _CV2_ERR = str(exc)
    np = None  # type: ignore
    cv2 = None  # type: ignore
    _rasp_cv = None  # type: ignore


def wrap90(deg: float) -> float:
    """Normaliza orientação de reta não-direcionada para (-90, +90]."""
    a = ((deg + 90.0) % 180.0) - 90.0
    if a <= -90.0:
        a += 180.0
    return a


def _encode_png_rgb(width: int, height: int, rgb_bytes: bytes) -> bytes:
    """Codifica um buffer RGB24 em PNG válido usando apenas stdlib (zlib + struct)."""
    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack("!I", len(data)) + tag + data + struct.pack("!I", crc)

    stride = width * 3
    raw = bytearray()
    for y in range(height):
        raw.append(0)  # filtro None
        off = y * stride
        raw.extend(rgb_bytes[off:off + stride])

    ihdr = struct.pack("!IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", ihdr)
        + chunk(b"IDAT", zlib.compress(bytes(raw), level=1))
        + chunk(b"IEND", b"")
    )


class _LiteHampelKalman:
    """Espelho puro-Python de RobustDisparityKalmanFilter (sem depender de NumPy)."""

    def __init__(self):
        self.win: deque = deque(maxlen=9)
        self.d_est: Optional[float] = None
        self.p_cov = 1.0
        self.missed = 0

    def reset(self):
        self.win.clear()
        self.d_est = None
        self.p_cov = 1.0
        self.missed = 0

    def update(self, d_raw: Optional[float], std_sp: float = 0.5) -> Optional[float]:
        if d_raw is None or d_raw <= 0.5:
            self.missed += 1
            if self.missed > 10:
                self.reset()
            return self.d_est
        self.missed = 0
        self.win.append(d_raw)
        med = statistics.median(self.win)
        mad = statistics.median([abs(v - med) for v in self.win])
        sig = max(0.35, 1.4826 * mad)
        is_spike = len(self.win) >= 4 and abs(d_raw - med) > 2.0 * sig
        if is_spike:
            d_h = med
            r_eff = (0.50 + std_sp * std_sp) * 4.0
        else:
            inliers = [v for v in self.win if abs(v - med) <= 2.0 * sig]
            d_h = sum(inliers) / len(inliers) if inliers else d_raw
            r_eff = 0.50 + std_sp * std_sp
        if self.d_est is None:
            self.d_est = d_h
            self.p_cov = 1.0
            return self.d_est
        p_pred = self.p_cov + 0.06
        innov = d_h - self.d_est
        if len(self.win) >= 5 and abs(innov) > 3.0 * sig:
            r_eff *= 3.0
        k = p_pred / (p_pred + r_eff)
        self.d_est = self.d_est + k * innov
        self.p_cov = (1.0 - k) * p_pred
        return self.d_est


class _LiteCircularAngle:
    """Espelho puro-Python de CircularAngleFilter (periodicidade 180° em 2θ)."""

    def __init__(self):
        self.sw: deque = deque(maxlen=7)
        self.cw: deque = deque(maxlen=7)
        self.se: Optional[float] = None
        self.ce: Optional[float] = None

    def update(self, ang_deg: Optional[float]) -> Optional[float]:
        if ang_deg is None:
            return math.degrees(math.atan2(self.se, self.ce)) / 2.0 if self.se is not None else None
        r2 = math.radians(ang_deg * 2.0)
        self.sw.append(math.sin(r2))
        self.cw.append(math.cos(r2))
        sm = statistics.median(self.sw)
        cm = statistics.median(self.cw)
        if self.se is None:
            self.se, self.ce = sm, cm
        else:
            self.se = 0.45 * sm + 0.55 * self.se
            self.ce = 0.45 * cm + 0.55 * self.ce
        n = math.hypot(self.se, self.ce)
        if n > 1e-9:
            self.se /= n
            self.ce /= n
        return math.degrees(math.atan2(self.se, self.ce)) / 2.0


class VirtualStereoVision:
    """Simulador de câmeras estéreo + pipeline de visão em malha fechada."""

    def __init__(
        self,
        get_sphere_state: Callable[[], dict],
        on_vision_cmd: Callable[[str], None],
        on_frame: Callable[[bytes], None],
    ):
        self.get_sphere_state = get_sphere_state
        self.on_vision_cmd = on_vision_cmd
        self.on_frame = on_frame

        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Cenário manipulável em tempo real pelo painel
        self.cable_world_deg = 25.0      # orientação real do cabo no mundo [graus]
        self.cable_dist_m = 1.40         # distância real esfera <-> cabo [m]
        self.scene_mode = "vegetation"   # "vegetation" | "asphalt" | "lab" | "custom"
        self.shadow_enabled = True       # sombra diagonal larga + sombra da esfera
        self.blob_enabled = False        # mancha escura lateral (testa max_rope_r)
        self.specular_glint = True       # reflexo especular solar no cabo metálico ACSR
        self.dynamic_light = False       # variação de exposição solar (nuvens passando)
        self.motion_blur = True          # desfoque de movimento proporcional a rate_z
        self.noise_level = 1.0           # fator de ruído CMOS [0..3]
        self.occluded = False            # oculta o cabo (testa perda de detecção)
        self.send_vision = True          # envia V<bearing> <D> ao STM (tecla 'v')
        self.use_real_opencv = _HAS_CV2  # usa pipeline real Raspberry/ se disponível
        self.spike_countdown = 0         # injeta spike de disparidade por N frames
        self.has_custom_bg = False

        # Cache de texturas realistas 1280x1280, vinheta óptica e pool de ruído CMOS
        self._terrain_cache: dict = {}
        self._custom_bg_bgr = None
        self._vignette_mask = None
        self._vig_q = None
        self._sh_xx_q = None
        self._sh_yy_q = None
        self._noise_pos_pool: list = []
        self._noise_neg_pool: list = []
        self._noise_idx = 0
        self._t0_vis = time.monotonic()

        # Telemetria da visão
        self.fps = 0.0
        self.detected = False
        self.true_bearing_deg = 0.0
        self.meas_bearing_deg = 0.0
        self.meas_dist_m = -1.0
        self.raw_disp_px = 0.0
        self.filt_disp_px = 0.0
        self.engine_name = "OpenCV Real (Raspberry/)" if _HAS_CV2 else "Simulador Leve (Pure Python)"

        # Parâmetros estéreo equivalentes ao configs.py (@ escala 50% = 640x360)
        self.f_rect = 788.537
        self.baseline = 0.2509
        self.conv_dist_m = 2.2
        self.delta_u = (self.f_rect * self.baseline) / (2.0 * self.conv_dist_m)
        self.cx_offset = -2.0 * self.delta_u

        # Filtros para modo leve
        self._lite_kalman = _LiteHampelKalman()
        self._lite_angle = _LiteCircularAngle()

        # Geometria real OpenCV (se disponível)
        self._cv_geometry = None
        self.recorder = None
        if _HAS_CV2:
            self._init_opencv_geometry()
            self._init_realistic_assets()
            try:
                from raw_recorder import RawCameraRecorder
                rec_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gravacoes")
                self.recorder = RawCameraRecorder(base_dir=rec_dir, nominal_fps=15.0)
            except Exception:
                self.recorder = None

    def _init_realistic_assets(self) -> None:
        """Pré-gera vinheta óptica, malha de sombra 1/4, pool de ruído CMOS e texturas 1280x1280."""
        w, h = 640, 360
        wq, hq = w // 4, h // 4
        yy_q, xx_q = np.mgrid[0:hq, 0:wq].astype(np.float32)
        self._sh_xx_q = xx_q * 4.0
        self._sh_yy_q = yy_q * 4.0

        nx = (self._sh_xx_q - w * 0.5) / (w * 0.55)
        ny = (self._sh_yy_q - h * 0.5) / (h * 0.55)
        self._vig_q = np.clip(1.0 - 0.24 * (nx * nx + ny * ny), 0.62, 1.0).astype(np.float32)
        vig_full = cv2.resize(self._vig_q, (w, h), interpolation=cv2.INTER_LINEAR)
        self._vignette_mask = vig_full[:, :, None]

        # Pool de 8 quadros de ruído gaussiano CMOS (uint8 pos/neg para cv2.add/subtract em SIMD)
        rng = np.random.default_rng(707)
        self._noise_pos_pool = []
        self._noise_neg_pool = []
        for _ in range(8):
            n_f = rng.normal(0.0, 4.2, size=(h, w, 3))
            self._noise_pos_pool.append(np.clip(n_f, 0.0, 40.0).astype(np.uint8))
            self._noise_neg_pool.append(np.clip(-n_f, 0.0, 40.0).astype(np.uint8))

        bg_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "backgrounds")
        for mode in ("vegetation", "asphalt", "lab"):
            img_path = os.path.join(bg_dir, f"{mode}.jpg")
            loaded = cv2.imread(img_path, cv2.IMREAD_COLOR) if os.path.exists(img_path) else None
            if loaded is not None and loaded.size > 0:
                bg = cv2.resize(loaded, (1280, 1280), interpolation=cv2.INTER_AREA)
                # Profundidade de campo óptica realista (lente focada no cabo a ~1,5 m;
                # terreno a 10-15 m abaixo aparece naturalmente desfocado pelo bokeh da lente)
                blur_k = (11, 11) if mode == "vegetation" else (9, 9)
                blur_sig = 2.4 if mode == "vegetation" else 1.8
                self._terrain_cache[mode] = cv2.GaussianBlur(bg, blur_k, blur_sig)
            else:
                self._terrain_cache[mode] = self._generate_terrain(mode)

    @staticmethod
    def _fractal_noise(size: int, octaves, seed: int):
        rng = np.random.default_rng(seed)
        acc = np.zeros((size, size), dtype=np.float32)
        w_tot = 0.0
        for grid_n, weight in octaves:
            base = rng.random((grid_n, grid_n), dtype=np.float32)
            up = cv2.resize(base, (size, size), interpolation=cv2.INTER_CUBIC)
            acc += up * weight
            w_tot += weight
        return acc / max(w_tot, 1e-6)

    def _generate_terrain(self, mode: str):
        S = 1280
        if mode == "vegetation":
            # Mata / pasto / solo visto de cima (~12 m abaixo) com DoF natural
            n_macro = self._fractal_noise(S, [(8, 0.5), (20, 0.35), (48, 0.15)], seed=11)
            n_mid = self._fractal_noise(S, [(32, 0.45), (96, 0.35), (220, 0.20)], seed=23)
            n_fine = self._fractal_noise(S, [(180, 0.6), (420, 0.4)], seed=37)
            # Paleta realista de campo ensolarado (verde-oliva + palha + terra clara)
            b = 88.0 + 42.0 * n_macro + 26.0 * n_mid + 14.0 * n_fine
            g = 128.0 + 54.0 * n_macro + 36.0 * n_mid + 18.0 * n_fine
            r = 108.0 + 48.0 * n_macro + 28.0 * n_mid + 16.0 * n_fine
            # Manchas suaves de solo claro / pasto seco
            dry = np.clip((n_macro - 0.56) * 2.8, 0.0, 1.0)
            r += 42.0 * dry
            g += 28.0 * dry
            b += 18.0 * dry
            # Copas / depressões levemente mais escuras
            canopy = np.clip((0.36 - n_mid) * 2.5, 0.0, 1.0)
            r -= 32.0 * canopy
            g -= 24.0 * canopy
            b -= 22.0 * canopy
            img = np.stack([b, g, r], axis=-1)
            img = np.clip(img, 30, 235).astype(np.uint8)
            return cv2.GaussianBlur(img, (5, 5), 1.1)

        if mode == "asphalt":
            # Estrada / brita / concreto ao sol com textura granular e rachaduras sutis
            n_macro = self._fractal_noise(S, [(10, 0.55), (28, 0.45)], seed=51)
            n_grit = self._fractal_noise(S, [(110, 0.45), (320, 0.55)], seed=67)
            base = 138.0 + 36.0 * n_macro + 34.0 * (n_grit - 0.5)
            img = np.stack([base - 4.0, base, base + 5.0], axis=-1)
            img = np.clip(img, 40, 235).astype(np.uint8)
            # Pequenas pedras e marcas de pneu suaves
            rng = np.random.default_rng(79)
            for _ in range(180):
                px = int(rng.integers(20, S - 20))
                py = int(rng.integers(20, S - 20))
                rad = int(rng.integers(2, 6))
                col = int(rng.integers(115, 205))
                cv2.circle(img, (px, py), rad, (col - 4, col, col + 4), -1)
            return cv2.GaussianBlur(img, (3, 3), 0.7)

        # mode == "lab": Pátio / laje de concreto claro com juntas de dilatação suaves
        n_conc = self._fractal_noise(S, [(12, 0.5), (48, 0.35), (160, 0.15)], seed=91)
        base = 174.0 + 28.0 * (n_conc - 0.5)
        img = np.stack([base - 3.0, base, base + 4.0], axis=-1)
        img = np.clip(img, 60, 240).astype(np.uint8)
        for pos in range(160, S, 220):
            cv2.line(img, (pos, 0), (pos, S), (146, 148, 152), 2)
            cv2.line(img, (0, pos), (S, pos), (146, 148, 152), 2)
        return cv2.GaussianBlur(img, (5, 5), 0.9)

    def set_custom_background(self, image_bytes: bytes) -> bool:
        """Carrega uma foto real enviada pelo usuário para servir de fundo do simulador."""
        if not _HAS_CV2 or not image_bytes:
            return False
        arr = np.frombuffer(image_bytes, dtype=np.uint8)
        decoded = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if decoded is None or decoded.size == 0:
            return False
        # Normaliza para 1280x1280 com crop central mantendo proporção
        ih, iw = decoded.shape[:2]
        side = min(iw, ih)
        x0 = (iw - side) // 2
        y0 = (ih - side) // 2
        sq = decoded[y0:y0 + side, x0:x0 + side]
        bg = cv2.resize(sq, (1280, 1280), interpolation=cv2.INTER_AREA)
        with self._lock:
            self._custom_bg_bgr = bg
            self.has_custom_bg = True
            self.scene_mode = "custom"
        return True

    def _init_opencv_geometry(self) -> None:
        cmtx0 = np.array([
            [1577.07471815, 0.0, 700.20379270],
            [0.0, 1577.07471815, 486.80694469],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        dist0 = np.zeros((1, 5), dtype=np.float64)
        cmtx1 = np.array([
            [1577.07471815, 0.0, 611.88354212],
            [0.0, 1577.07471815, 436.91619332],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        dist1 = np.zeros((1, 5), dtype=np.float64)
        R_rel = np.eye(3, dtype=np.float64)
        T_rel = np.array([[0.25091677], [0.0], [0.0]], dtype=np.float64)
        scale = 0.5
        cm0 = _rasp_cv.scale_intrinsics(cmtx0, scale)
        cm1 = _rasp_cv.scale_intrinsics(cmtx1, scale)
        self._cv_geometry = _rasp_cv.build_rectification(
            cm0, dist0, cm1, dist1, R_rel, T_rel, (640, 360), scale=scale
        )
        self.f_rect = float(self._cv_geometry["f_rect"])
        self.baseline = float(self._cv_geometry["baseline"])
        self.cx_offset = float(self._cv_geometry["cx_offset"])

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True, name="sim-vision")
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self.recorder is not None:
            self.recorder.stop()

    def handle_record_action(self, action: str = "status", label: str = "") -> dict:
        if self.recorder is None:
            return {"available": False, "recording": False, "error": "OpenCV indisponível para gravação."}
        if action == "start":
            return self.recorder.start(label=label or self.scene_mode)
        if action == "stop":
            return self.recorder.stop()
        if action == "toggle":
            return self.recorder.toggle()
        return self.recorder.get_status()

    def inject_spike(self, frames: int = 2) -> None:
        with self._lock:
            self.spike_countdown = max(self.spike_countdown, int(frames))

    def _loop(self) -> None:
        period = 1.0 / 15.0  # 15 FPS suave
        t_prev = time.monotonic() - period
        self.fps = 15.0
        while self._running:
            t0 = time.monotonic()
            dt = max(t0 - t_prev, 1e-3)
            t_prev = t0
            self.fps = 0.85 * self.fps + 0.15 * min(60.0, 1.0 / dt)

            st = self.get_sphere_state()
            sphere_yaw = float(st.get("yaw_deg", 0.0))

            with self._lock:
                cable_world = self.cable_world_deg
                dist_m = max(0.35, min(4.5, self.cable_dist_m))
                scene_mode = self.scene_mode
                shadow = self.shadow_enabled
                blob = self.blob_enabled
                glint = self.specular_glint
                dyn_light = self.dynamic_light
                m_blur = self.motion_blur
                noise = self.noise_level
                occluded = self.occluded
                send_v = self.send_vision
                use_cv = _HAS_CV2 and self.use_real_opencv
                spike_now = self.spike_countdown > 0
                if self.spike_countdown > 0:
                    self.spike_countdown -= 1

            true_bearing = wrap90(cable_world - sphere_yaw)
            self.true_bearing_deg = true_bearing

            try:
                if use_cv:
                    frame_bytes, b_out, d_out, ok = self._step_opencv(
                        true_bearing, dist_m, scene_mode, shadow, blob, glint,
                        dyn_light, m_blur, noise, occluded, spike_now, st, send_v
                    )
                    self.engine_name = f"OpenCV Real ({scene_mode})"
                else:
                    frame_bytes, b_out, d_out, ok = self._step_lite(
                        true_bearing, dist_m, shadow, blob, noise, occluded, spike_now
                    )
                    self.engine_name = "Simulador Leve (Pure Python)"
            except Exception as exc:
                print(f"[SIM-VISION] Erro no frame ({exc}) — usando fallback leve.")
                frame_bytes, b_out, d_out, ok = self._step_lite(
                    true_bearing, dist_m, shadow, blob, noise, occluded, spike_now
                )
                self.engine_name = "Simulador Leve (Fallback)"

            self.detected = ok
            if ok and b_out is not None:
                self.meas_bearing_deg = b_out
                self.meas_dist_m = d_out if d_out is not None else -1.0
                if send_v:
                    self.on_vision_cmd(f"V{b_out:.2f} {self.meas_dist_m:.2f}")
            else:
                self.meas_dist_m = -1.0

            if frame_bytes is not None:
                self.on_frame(frame_bytes)

            elapsed = time.monotonic() - t0
            sleep_s = max(0.005, period - elapsed)
            time.sleep(sleep_s)

    # ---------------------------------------------------- Engine A: OpenCV REAL

    def _synth_cv_frame(
        self, w: int, h: int, bearing_deg: float, dist_m: float,
        x_shift_cable: float, x_shift_ground: float,
        sphere_yaw: float, sway_x_px: float, sway_y_px: float, rate_z_dps: float,
        scene_mode: str, shadow: bool, blob: bool, glint: bool,
        dyn_light: bool, m_blur: bool, noise: float, occluded: bool
    ):
        # 1. Fundo realista 3D rotacionado pelo yaw e transladado pelo balanço + paralaxe do solo (Z~12m)
        if scene_mode == "custom" and self._custom_bg_bgr is not None:
            terrain = self._custom_bg_bgr
        else:
            terrain = self._terrain_cache.get(scene_mode)
            if terrain is None:
                terrain = self._terrain_cache["vegetation"]

        S = terrain.shape[0]
        M = cv2.getRotationMatrix2D((S * 0.5, S * 0.5), sphere_yaw, 1.0)
        M[0, 2] += (w * 0.5 - S * 0.5) + x_shift_ground + sway_x_px * 0.35
        M[1, 2] += (h * 0.5 - S * 0.5) + sway_y_px * 0.35
        bgr = cv2.warpAffine(terrain, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)

        # 2 + 3. Iluminação combinada (sombras + nuvens) em 1/4 de resolução + cv2.multiply uint8 SIMD
        if shadow or dyn_light:
            if shadow:
                sh = (self._sh_xx_q - (w * 0.5 - 45.0 + x_shift_ground)) * 0.72 + (self._sh_yy_q - (h * 0.5 + 22.0)) * 0.69
                mask_tower = 1.0 / (1.0 + np.exp(-sh / 9.0))
                sx_s = (self._sh_xx_q - (w * 0.5 + 52.0 + x_shift_ground)) / 78.0
                sy_s = (self._sh_yy_q - (h * 0.5 - 38.0)) / 62.0
                sphere_sh = np.exp(-1.4 * (sx_s * sx_s + sy_s * sy_s))
                atten_q = (1.0 - 0.34 * (1.0 - mask_tower)) * (1.0 - 0.24 * sphere_sh)
            else:
                atten_q = np.ones_like(self._vig_q)

            if dyn_light:
                t_now = time.monotonic() - self._t0_vis
                sun_gain = 1.0 + 0.22 * math.sin(t_now * 0.55) + 0.08 * math.sin(t_now * 1.37)
                atten_q = atten_q * sun_gain

            # Reaproveita ganho 0..255 (128 = 1.0x) em uint8 para permitir sun_gain > 1.0 sem float32 full-res
            illum_q = np.clip(atten_q * 128.0, 0.0, 255.0).astype(np.uint8)
            illum_full = cv2.resize(illum_q, (w, h), interpolation=cv2.INTER_LINEAR)
            illum_bgr = cv2.cvtColor(illum_full, cv2.COLOR_GRAY2BGR)
            bgr = cv2.multiply(bgr, illum_bgr, scale=1.0 / 128.0)

        # 4. Mancha escura opcional (testa corte de espessura max_rope_r)
        if blob:
            bx = int(round(w * 0.5 + 78 + x_shift_ground))
            by = int(round(h * 0.5 + 52))
            cv2.ellipse(bgr, (bx, by), (17, 13), 18, 0, 360, (48, 52, 54), -1, cv2.LINE_AA)

        # 5. Cabo metálico ACSR realista com espessura física ∝ 1/D, trançado e brilho solar
        if not occluded:
            rad = math.radians(bearing_deg)
            ux, uy = math.sin(rad), math.cos(rad)
            nx, ny = -uy, ux  # normal ao cabo
            cx = w * 0.5 + x_shift_cable + sway_x_px
            cy = h * 0.5 + sway_y_px

            # Diâmetro físico real ~22 mm projetado na câmera (limitado a 3..15 px)
            diam_px = int(round(max(3.0, min(15.0, (self.f_rect * 0.020) / max(dist_m, 0.35)))))
            p1 = (int(round(cx - ux * 280.0)), int(round(cy - uy * 280.0)))
            p2 = (int(round(cx + ux * 280.0)), int(round(cy + uy * 280.0)))

            # Sombra suave projetada pelo cabo no fundo
            sh_off_x, sh_off_y = 6, 5
            overlay_sh = bgr.copy()
            cv2.line(overlay_sh, (p1[0] + sh_off_x, p1[1] + sh_off_y),
                     (p2[0] + sh_off_x, p2[1] + sh_off_y), (25, 28, 30), max(diam_px + 2, 5), cv2.LINE_AA)
            cv2.addWeighted(bgr, 0.78, overlay_sh, 0.22, 0, dst=bgr)

            # Corpo principal escuro do cabo (alumínio oxidado / aço)
            cv2.line(bgr, p1, p2, (36, 39, 43), diam_px, cv2.LINE_AA)

            # Textura helicoidal sutil de fios trançados (ACSR)
            if diam_px >= 5:
                strand_step = max(7, int(diam_px * 1.4))
                for s_pos in range(-240, 240, strand_step):
                    mx = cx + ux * s_pos
                    my = cy + uy * s_pos
                    a_pt = (int(round(mx - nx * (diam_px * 0.32))), int(round(my - ny * (diam_px * 0.32))))
                    b_pt = (int(round(mx + nx * (diam_px * 0.32) + ux * 3)), int(round(my + ny * (diam_px * 0.32) + uy * 3)))
                    cv2.line(bgr, a_pt, b_pt, (56, 60, 66), 1, cv2.LINE_AA)

            # Brilho especular solar na lateral iluminada do cilindro metálico (cor pré-mesclada, sem cópia de frame)
            if glint and diam_px >= 4:
                g_off = diam_px * 0.22
                gp1 = (int(round(cx - ux * 280.0 + nx * g_off)), int(round(cy - uy * 280.0 + ny * g_off)))
                gp2 = (int(round(cx + ux * 280.0 + nx * g_off)), int(round(cy + uy * 280.0 + ny * g_off)))
                cv2.line(bgr, gp1, gp2, (59, 63, 67), max(1, diam_px // 4), cv2.LINE_AA)

        # 6. Desfoque de movimento quando a esfera gira rápido (rate_z)
        if m_blur and abs(rate_z_dps) > 12.0:
            k_mb = 5 if abs(rate_z_dps) > 35.0 else 3
            bgr = cv2.GaussianBlur(bgr, (k_mb, k_mb), 0)

        # 7. Vinheta óptica + Ruído de sensor CMOS realista em uint8 SIMD (sem float32 nem rng/frame)
        vig_u8 = getattr(self, "_vig_bgr_u8", None)
        if vig_u8 is None:
            v_u8 = np.clip(self._vignette_mask[:, :, 0] * 255.0, 0.0, 255.0).astype(np.uint8)
            vig_u8 = cv2.cvtColor(v_u8, cv2.COLOR_GRAY2BGR)
            self._vig_bgr_u8 = vig_u8
        bgr = cv2.multiply(bgr, vig_u8, scale=1.0 / 255.0)

        if noise > 0.0 and self._noise_pos_pool:
            idx = self._noise_idx % len(self._noise_pos_pool)
            self._noise_idx += 1
            np_u8 = self._noise_pos_pool[idx]
            nn_u8 = self._noise_neg_pool[idx]
            if abs(noise - 1.0) < 0.05:
                bgr = cv2.add(bgr, np_u8)
                bgr = cv2.subtract(bgr, nn_u8)
            else:
                bgr = cv2.addWeighted(bgr, 1.0, np_u8, float(noise), 0.0)
                bgr = cv2.addWeighted(bgr, 1.0, nn_u8, -float(noise), 0.0)
        return bgr

    def _step_opencv(
        self, bearing_deg: float, dist_m: float, scene_mode: str,
        shadow: bool, blob: bool, glint: bool, dyn_light: bool, m_blur: bool,
        noise: float, occluded: bool, spike_now: bool, st: dict, send_v: bool
    ):
        w, h = 640, 360
        cx, cy, roi_radius = w // 2, h // 2, 150
        # Disparidade física real do cabo (em D) e do solo distante (Z_solo = 12 m)
        disp_true = (self.f_rect * self.baseline) / max(dist_m, 0.35)
        if spike_now:
            disp_true = max(25.0, disp_true - 42.0)  # queda súbita -> spike hiperbólico em Z!
        u_diff_cable = (self.cx_offset - disp_true) if self.cx_offset >= 0 else (self.cx_offset + disp_true)

        disp_ground = (self.f_rect * self.baseline) / 12.0
        u_diff_ground = (self.cx_offset - disp_ground) if self.cx_offset >= 0 else (self.cx_offset + disp_ground)
        # Limita shift do terreno para manter composição centrada
        u_diff_ground = max(-70.0, min(70.0, u_diff_ground))

        sphere_yaw = float(st.get("yaw_deg", 0.0))
        rate_z_dps = float(st.get("rate_z_dps", 0.0))
        # Balanço da esfera desloca sutilmente o cabo e o terreno na imagem
        sway_x_px = max(-45.0, min(45.0, float(st.get("sx_deg", 0.0)) * 2.2))
        sway_y_px = max(-35.0, min(35.0, float(st.get("sy_deg", 0.0)) * 2.2))

        rect_l = self._synth_cv_frame(
            w, h, bearing_deg, dist_m, +0.5 * u_diff_cable, +0.5 * u_diff_ground,
            sphere_yaw, sway_x_px, sway_y_px, rate_z_dps,
            scene_mode, shadow, blob, glint, dyn_light, m_blur, noise, occluded
        )
        rect_r = self._synth_cv_frame(
            w, h, bearing_deg, dist_m, -0.5 * u_diff_cable, -0.5 * u_diff_ground,
            sphere_yaw, sway_x_px, sway_y_px, rate_z_dps,
            scene_mode, shadow, blob, glint, dyn_light, m_blur, noise, occluded
        )

        # Atualiza HUD dict interno da visão com dados do STM virtual
        td = sys.modules["serial_communication"].telemetria_dados
        td["yaw"] = st.get("yaw_deg", 0.0)
        td["yaw_des"] = st.get("desired_yaw", 0.0)
        td["rate_z"] = st.get("rate_z_dps", 0.0)
        td["yaw_ativo"] = 1 if st.get("yaw_ativo") else 0
        td["swing_ativo"] = 1 if st.get("anti_balanco_ativo") else 0
        td["D"] = st.get("vision_D", -1.0)

        # Grava apenas a entrada crua das câmeras virtuais (antes de qualquer detecção/overlay)
        if self.recorder is not None and self.recorder.is_recording:
            self.recorder.submit(rect_l, rect_r, telemetry=td)

        recon, roi_bin_l, roi_bin_r, _, _ = _rasp_cv.detectar_e_reconstruir(
            rect_l, rect_r, self._cv_geometry, cx, cy, roi_radius, 0.5
        )

        vis_l = rect_l
        vis_r = rect_r

        b_out, d_out, ok = None, -1.0, False
        if recon is not None:
            ok = True
            b_out = float(recon["bearing"])
            d_out = float(recon["distance"])
            self.raw_disp_px = float(recon.get("best_disp") or 0.0)
            self.filt_disp_px = float(recon.get("filtered_disp") or 0.0)
            _rasp_cv.desenhar_segmento(vis_l, recon["left"], (0, 255, 0), 3)
            _rasp_cv.desenhar_segmento(vis_r, recon["right"], (0, 255, 0), 3)
            stats_str = f"SIM OPENCV [{scene_mode.upper()}] | D: {d_out:.2f}m | Bearing: {b_out:+.1f} deg"
            stats_col = (0, 255, 0)
        else:
            stats_str = f"SIM OPENCV [{scene_mode.upper()}] | SEM LINHA"
            stats_col = (0, 180, 255)

        for img in (vis_l, vis_r):
            cv2.circle(img, (cx, cy), roi_radius, (0, 255, 255), 1)
        row1 = cv2.hconcat([vis_l, vis_r])
        row2 = getattr(_rasp_cv.detectar_e_reconstruir, "last_sgbm_panel", np.zeros((h, w * 2, 3), dtype=np.uint8))
        cv2.line(row1, (w, 0), (w, h), (90, 90, 90), 2)
        cv2.line(row2, (0, 0), (w * 2, 0), (90, 90, 90), 2)
        grid = cv2.vconcat([row1, row2])
        _rasp_cv.draw_mini_hud(grid, self.fps, stats_str, stats_col, send_v)

        if self.recorder is not None and self.recorder.is_recording:
            rec_st = self.recorder.get_status()
            dur_i = int(rec_st.get("duration_s", 0.0))
            rec_txt = f"REC RAW {dur_i // 60:02d}:{dur_i % 60:02d}"
            dw = grid.shape[1]
            cv2.rectangle(grid, (dw - 172, 8), (dw - 10, 36), (18, 18, 80), -1)
            cv2.rectangle(grid, (dw - 172, 8), (dw - 10, 36), (40, 40, 235), 1)
            if int(time.monotonic() * 2) % 2 == 0:
                cv2.circle(grid, (dw - 156, 22), 5, (30, 30, 255), -1)
            cv2.putText(grid, rec_txt, (dw - 144, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)

        # Redimensiona com INTER_LINEAR (3x mais rápido que INTER_AREA) para stream MJPEG fluido
        grid_small = cv2.resize(grid, (960, int(grid.shape[0] * 960 / grid.shape[1])), interpolation=cv2.INTER_LINEAR)
        ret, jpg = cv2.imencode(".jpg", grid_small, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        return (jpg.tobytes() if ret else None), b_out, d_out, ok

    # ---------------------------------------------------- Engine B: Pure Python PNG

    def _step_lite(
        self, bearing_deg: float, dist_m: float, shadow: bool, blob: bool,
        noise: float, occluded: bool, spike_now: bool
    ):
        disp_true = (self.f_rect * self.baseline) / max(dist_m, 0.35)
        if occluded:
            self._lite_kalman.update(None)
            self.raw_disp_px = 0.0
            d_filt = self._lite_kalman.d_est
            self.filt_disp_px = d_filt or 0.0
            b_out, d_out, ok = None, -1.0, False
        else:
            d_meas = disp_true + random.gauss(0.0, 0.7 * max(noise, 0.1))
            if spike_now:
                d_meas = max(25.0, d_meas - 42.0)
            b_meas = wrap90(bearing_deg + random.gauss(0.0, 0.45 * max(noise, 0.1)))
            self.raw_disp_px = d_meas
            d_filt = self._lite_kalman.update(d_meas, std_sp=0.45)
            self.filt_disp_px = d_filt or d_meas
            b_out = self._lite_angle.update(b_meas)
            d_out = (self.f_rect * self.baseline) / max(self.filt_disp_px, 1.0)
            ok = True

        # Renderiza visualização limpa 480x200 (Cam1 Esquerda | Cam2 Direita) em PNG puro-stdlib
        W, H = 480, 200
        half = W // 2
        buf = bytearray(W * H * 3)
        rad = math.radians(bearing_deg)
        c_ang, s_ang = math.cos(rad), math.sin(rad)
        u_diff = (disp_true + self.cx_offset) * (half / 640.0)
        roi_r = 76
        cy = H // 2

        for cam_i in (0, 1):
            ox = cam_i * half
            cx = ox + half // 2
            x_off = (+0.5 * u_diff) if cam_i == 0 else (-0.5 * u_diff)
            for y in range(H):
                dy = y - cy
                row_base = y * W * 3
                for lx in range(half):
                    x = ox + lx
                    dx = lx - half // 2
                    r_roi = math.hypot(dx, dy)
                    v = 182 - int(dy * 0.08) + int(dx * 0.06)
                    if shadow and (dx * 0.72 + dy * 0.69) < -12:
                        v -= 52
                    if blob and ((dx - 38) ** 2 + (dy - 26) ** 2) < 100:
                        v -= 95
                    # Cabo escuro
                    d_perp = abs((dx - x_off) * c_ang - dy * s_ang)
                    is_cable = (not occluded) and (d_perp < 2.6)
                    is_axis = ok and (r_roi < roi_r) and (d_perp < 1.1)
                    is_ring = abs(r_roi - roi_r) < 1.2
                    idx = row_base + x * 3
                    if is_ring:
                        buf[idx] = 250; buf[idx + 1] = 204; buf[idx + 2] = 21
                    elif is_axis:
                        buf[idx] = 34; buf[idx + 1] = 211; buf[idx + 2] = 100
                    elif is_cable:
                        buf[idx] = 38; buf[idx + 1] = 42; buf[idx + 2] = 48
                    else:
                        v = max(20, min(235, v))
                        buf[idx] = v; buf[idx + 1] = v; buf[idx + 2] = v

        # Linha divisória central
        for y in range(H):
            idx = (y * W + half) * 3
            buf[idx] = 56; buf[idx + 1] = 189; buf[idx + 2] = 248

        return _encode_png_rgb(W, H, bytes(buf)), b_out, d_out, ok

    def get_debug_state(self) -> dict:
        with self._lock:
            return {
                "engine": self.engine_name,
                "has_opencv": _HAS_CV2,
                "opencv_note": _CV2_ERR if not _HAS_CV2 else "ok",
                "use_real_opencv": self.use_real_opencv,
                "fps": round(self.fps, 1),
                "detected": self.detected,
                "cable_world_deg": round(self.cable_world_deg, 1),
                "cable_dist_m": round(self.cable_dist_m, 2),
                "true_bearing_deg": round(self.true_bearing_deg, 2),
                "meas_bearing_deg": round(self.meas_bearing_deg, 2),
                "meas_dist_m": round(self.meas_dist_m, 2),
                "raw_disp_px": round(self.raw_disp_px, 1),
                "filt_disp_px": round(self.filt_disp_px, 1),
                "shadow_enabled": self.shadow_enabled,
                "blob_enabled": self.blob_enabled,
                "scene_mode": self.scene_mode,
                "specular_glint": self.specular_glint,
                "dynamic_light": self.dynamic_light,
                "motion_blur": self.motion_blur,
                "has_custom_bg": self.has_custom_bg,
                "noise_level": round(self.noise_level, 2),
                "occluded": self.occluded,
                "send_vision": self.send_vision,
            }
