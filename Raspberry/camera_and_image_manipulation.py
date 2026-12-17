import cv2
import numpy as np

from serial_communication import telemetria_dados  # noqa: F401
from filtros_estatisticos import (
    filtrar_disparidades_espaciais,
    RobustDisparityKalmanFilter,
    CircularAngleFilter,
)


# ===========================================================================
# PRE-PROCESSAMENTO E CONFIGURACOES ANTI-SOMBRA
# ===========================================================================

CLAHE_CLIP_LIMIT = 1.4           # Reduzido de 2.0 para não amplificar sombras suaves no fundo
CLAHE_TILE_GRID_SIZE = (8, 8)

clahe = cv2.createCLAHE(
    clipLimit=CLAHE_CLIP_LIMIT,
    tileGridSize=CLAHE_TILE_GRID_SIZE
)

USE_ADAPTIVE_THRESHOLD = True
ADAPTIVE_BLOCK_SIZE = 65         # Média uniforme (MEAN_C) > diâmetro do cabo até D=0,55 m (evita ocar o centro)
ADAPTIVE_C = 10                  # Rigoroso contra penumbras e folhas escuras de vegetação

# --- FILTROS ANTI-SOMBRA (BLACK-HAT + ESPESSURA + VALE BILATERAL) ---
BLACKHAT_KERNEL_BASE = 51        # Cobre cabos próximos (~16 px @ 50%) mantendo rejeição de sombras largas (>50 px)
BLACKHAT_MIN_PROMINENCE = 15     # Contraste mínimo (0..255) no Black-Hat (suprime ruído de folhas e brita)
MIN_ROPE_RADIUS_BASE = 1.1       # Meia-espessura mínima da corda (px)
MAX_ROPE_RADIUS_BASE = 18.0      # Meia-espessura máxima da corda na escala 1.0 (cobre D=0,55..4 m sem perfurar o centro)
VALLEY_MIN_BILATERAL_DIFF = 7.5  # Diferença mínima de brilho exigida nos DOIS lados da reta (elimina borda de sombra)

MAX_CANDIDATE_LINES = 10
MIN_LINE_LENGTH_FACTOR = 0.40    # Cabo atravessa a ROI (>=40% do raio); filtra fragmentos curtos de folhagem sem perder cabos próximos

# Agrupamento de segmentos colineares da mesma crista central
CLUSTER_ANGLE_TOL_DEG = 10.0
CLUSTER_RHO_TOL_PX = 12.0
RIDGE_CORRIDOR_HALF_PX = 8

# Limites geométricos amplos (nunca descarta uma linha válida como 2D)
MAX_DISTANCE = 6.0
MIN_DISTANCE = 0.15
MIN_PLANE_SINE = 0.015
MIN_COMMON_SEGMENT_LENGTH = 0.02
MIN_RAY_DEPTH = 0.05

# Distância de convergência digital ("envesgamento digital" em metros).
DIGITAL_CONVERGENCE_DIST_M = 2.2

DISTANCE_SAMPLES = 30
SCANLINE_HALF_WIN_PX = 10

# Instâncias globais dos filtros estatísticos (Hampel + Kalman 1D na disparidade e Circular no ângulo)
_disp_kalman_filter = RobustDisparityKalmanFilter(
    window_size=9,
    hampel_k=2.0,
    q_process=0.06,
    r_base=0.50,
    gate_k=3.0,
    max_missed_frames=10
)
_angle_filter = CircularAngleFilter(window_size=7, alpha_ema=0.45)

_prev_bearing_l = None
_prev_bearing_r = None
_last_valid_distance = -1.0

_KERNEL_CACHE = {}
_VALLEY_ALPHAS = np.linspace(0.08, 0.92, 16, dtype=np.float64)
_VALLEY_OFF_R = np.array([-2.0, -1.0, 0.0, 1.0, 2.0], dtype=np.float64)
_VALLEY_OFF_C = np.array([-1.5, 0.0, 1.5], dtype=np.float64)


def _get_kernel(shape, k):
    key = (shape, k)
    kern = _KERNEL_CACHE.get(key)
    if kern is None:
        kern = cv2.getStructuringElement(shape, (k, k))
        _KERNEL_CACHE[key] = kern
    return kern


def _preprocessar_recorte(crop_bgr, scale=0.5):
    """
    Combina filtro Morfológico Black-Hat (que suprime sombras largas e fundos escuros)
    com Adaptive Threshold de janela curta APENAS no recorte da ROI.
    """
    if crop_bgr is None or crop_bgr.size == 0:
        empty = np.zeros((1, 1), dtype=np.uint8)
        return empty, empty
    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
    enhanced = clahe.apply(gray)

    # 0. Supressão de brilho especular solar no eixo de cabos metálicos (ACSR):
    # Abertura morfológica 5x5 em tons de cinza ANTES do GaussianBlur apaga o filete
    # fino de reflexo solar sem fundir folhas vizinhas na vegetação.
    k_glint = 5 if scale >= 0.45 else 3
    no_glint = cv2.morphologyEx(enhanced, cv2.MORPH_OPEN, _get_kernel(cv2.MORPH_ELLIPSE, k_glint))
    blurred = cv2.GaussianBlur(no_glint, (5, 5), 0)

    # 1. Filtro Black-Hat com kernel retangular separável (~14x mais rápido que elipse no OpenCV):
    # destaca apenas estruturas escuras MAIS FINAS que k_bh; sombras largas desaparecem.
    k_bh = max(13, int(round(BLACKHAT_KERNEL_BASE * max(scale, 0.35))) | 1)
    blackhat = cv2.morphologyEx(blurred, cv2.MORPH_BLACKHAT, _get_kernel(cv2.MORPH_RECT, k_bh))

    _, mask_bh = cv2.threshold(
        blackhat,
        BLACKHAT_MIN_PROMINENCE,
        255,
        cv2.THRESH_BINARY
    )

    # 2. Threshold adaptativo de média uniforme (evita ocar o centro de cabos próximos)
    if USE_ADAPTIVE_THRESHOLD:
        block_size = max(15, int(round(ADAPTIVE_BLOCK_SIZE * max(scale, 0.45))) | 1)
        block_size = min(block_size, min(crop_bgr.shape[:2]) // 2 * 2 - 1)
        block_size = max(block_size, 3)

        bin_adapt = cv2.adaptiveThreshold(
            blurred,
            255,
            cv2.ADAPTIVE_THRESH_MEAN_C,
            cv2.THRESH_BINARY_INV,
            block_size,
            ADAPTIVE_C
        )
        # Só aceita como cabo se passar TANTO no Adaptive Threshold QUANTO no Black-Hat
        bin_crop = cv2.bitwise_and(bin_adapt, mask_bh)
    else:
        bin_crop = mask_bh

    # Limpeza morfológica compacta (3x3 separável): apaga pontos isolados sem fundir manchas
    kernel_clean = _get_kernel(cv2.MORPH_RECT, 3)
    bin_crop = cv2.morphologyEx(bin_crop, cv2.MORPH_OPEN, kernel_clean)
    bin_crop = cv2.morphologyEx(bin_crop, cv2.MORPH_CLOSE, kernel_clean)

    return bin_crop, blurred


def preprocessar_imagem(frame):
    bin_img, _ = _preprocessar_recorte(frame, scale=0.5)
    return bin_img


# ===========================================================================
# RETIFICAÇÃO COM CONVERGÊNCIA DIGITAL ("ENVESGAMENTO DIGITAL")
# ===========================================================================

def scale_intrinsics(cmtx, scale):
    m = cmtx.copy().astype(np.float64)
    m[0, 0] *= scale
    m[1, 1] *= scale
    m[0, 2] *= scale
    m[1, 2] *= scale
    return m


def build_rectification(
    cmtx0,
    dist0,
    cmtx1,
    dist1,
    R_rel,
    T_rel,
    img_size,
    scale=1.0
):
    R1r, R2r, P1, P2, Q, _, _ = cv2.stereoRectify(
        cmtx0,
        dist0,
        cmtx1,
        dist1,
        img_size,
        R_rel,
        T_rel,
        flags=cv2.CALIB_ZERO_DISPARITY,
        alpha=0
    )

    K1_base = P1[:, :3].astype(np.float64)
    K2_base = P2[:, :3].astype(np.float64)

    t_rect = np.linalg.solve(K2_base, P2[:, 3])
    C2_rect = -t_rect

    f_rect = float(P1[0, 0])
    baseline = float(np.linalg.norm(C2_rect))
    swap_left_right = bool(P2[0, 3] > 0)
    disp_sign = -1.0 if P2[0, 3] > 0 else 1.0

    delta_u = 0.0
    if DIGITAL_CONVERGENCE_DIST_M is not None and DIGITAL_CONVERGENCE_DIST_M > 0.15:
        raw_delta_u = (f_rect * float(C2_rect[0])) / (2.0 * float(DIGITAL_CONVERGENCE_DIST_M))
        max_shift = 0.28 * float(img_size[0])
        delta_u = float(np.clip(raw_delta_u, -max_shift, max_shift))
        P1[0, 2] -= delta_u
        P2[0, 2] += delta_u

    map1x, map1y = cv2.initUndistortRectifyMap(
        cmtx0,
        dist0,
        R1r,
        P1,
        img_size,
        cv2.CV_32FC1
    )

    map2x, map2y = cv2.initUndistortRectifyMap(
        cmtx1,
        dist1,
        R2r,
        P2,
        img_size,
        cv2.CV_32FC1
    )

    K1_rect = P1[:, :3].astype(np.float64)
    K2_rect = P2[:, :3].astype(np.float64)
    cx_offset = float(K1_rect[0, 2] - K2_rect[0, 2])

    return {
        "map1x": map1x,
        "map1y": map1y,
        "map2x": map2x,
        "map2y": map2y,
        "Q": Q,
        "P1": P1,
        "P2": P2,
        "K1": K1_rect,
        "K2": K2_rect,
        "C1": np.zeros(3, dtype=np.float64),
        "C2": C2_rect,
        "R1r": R1r,
        "R2r": R2r,
        "f_rect": f_rect,
        "baseline": baseline,
        "swap_lr": swap_left_right,
        "disp_sign": disp_sign,
        "cx_offset": cx_offset,
        "delta_u": delta_u,
        "scale": scale,
    }


# ===========================================================================
# DETECÇÃO POR CRISTA CENTRAL + REJEIÇÃO DE DEGRAU DE SOMBRA
# ===========================================================================

def bearing_com_sinal(x1, y1, x2, y2):
    angle = np.degrees(np.arctan2(x2 - x1, y2 - y1))

    if angle > 90:
        angle -= 180
    elif angle <= -90:
        angle += 180

    return float(angle)


def _diff_angular_180(a, b):
    d = abs(a - b) % 180.0
    return min(d, 180.0 - d)


def _media_angular_180(ang1, ang2, w1=1.0, w2=1.0):
    a1 = np.radians(ang1 * 2.0)
    a2 = np.radians(ang2 * 2.0)
    s = w1 * np.sin(a1) + w2 * np.sin(a2)
    c = w1 * np.cos(a1) + w2 * np.cos(a2)
    return float(np.degrees(np.arctan2(s, c)) / 2.0)


def _construir_candidata_de_segmento(x1, y1, x2, y2, score_weight=None):
    if y1 > y2 or (y1 == y2 and x1 > x2):
        x1, y1, x2, y2 = x2, y2, x1, y1

    length = float(np.hypot(x2 - x1, y2 - y1))
    if length < 1e-6:
        return None

    # Produto vetorial analítico (p1 x p2) em float puro: ~50x mais rápido que np.cross em 3 elementos
    la = float(y1 - y2)
    lb = float(x2 - x1)
    lc = float(x1 * y2 - x2 * y1)
    norm = float(np.hypot(la, lb))
    if norm < 1e-9:
        return None
    inv_n = 1.0 / norm
    line = np.array([la * inv_n, lb * inv_n, lc * inv_n], dtype=np.float64)

    return {
        "segment": (int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))),
        "segment_subpx": (float(x1), float(y1), float(x2), float(y2)),
        "line": line,
        "length": length,
        "weight": float(score_weight if score_weight is not None else length),
        "midpoint": ((x1 + x2) / 2.0, (y1 + y2) / 2.0),
        "bearing": bearing_com_sinal(x1, y1, x2, y2)
    }


def _validar_vale_bilateral(cand, gray_crop, dist_crop, x0_off, y0_off, max_rope_r):
    """
    Verifica se a reta candidata é realmente um VALE (escuro no meio e mais claro
    nos DOIS lados perpendiculares) e não a borda de uma sombra (claro de um lado
    e escuro do outro).
    """
    x1, y1, x2, y2 = cand["segment_subpx"]
    dx = x2 - x1
    dy = y2 - y1
    length = float(np.hypot(dx, dy))
    if length < 6.0:
        return False, 0.0

    nx = -dy / length
    ny = dx / length

    ch, cw = gray_crop.shape[:2]
    cx_s = (x1 + _VALLEY_ALPHAS * dx) - x0_off
    cy_s = (y1 + _VALLEY_ALPHAS * dy) - y0_off

    px0 = np.rint(cx_s).astype(np.int32)
    py0 = np.rint(cy_s).astype(np.int32)
    in_b = (py0 >= 0) & (py0 < ch) & (px0 >= 0) & (px0 < cw)
    valid_samples = int(np.count_nonzero(in_b))
    if valid_samples == 0:
        return False, 0.0

    # Verifica ±2 px na normal de forma vetorizada para tolerar curvatura/subpixel
    cx_v = cx_s[in_b]
    cy_v = cy_s[in_b]
    ox = np.clip(np.rint(cx_v[:, None] + _VALLEY_OFF_R[None, :] * nx).astype(np.int32), 0, cw - 1)
    oy = np.clip(np.rint(cy_v[:, None] + _VALLEY_OFF_R[None, :] * ny).astype(np.int32), 0, ch - 1)
    best_d = np.max(dist_crop[oy, ox], axis=1)

    hits_mask = best_d > 0.5
    hits_on_cable = int(np.count_nonzero(hits_mask))
    coverage = float(hits_on_cable / valid_samples)
    # Rejeita alinhamentos esparsos de folhas/brita unidos apenas pelo maxLineGap
    if valid_samples >= 6 and coverage < 0.48:
        return False, 0.0

    est_r = float(np.median(best_d[hits_mask])) if hits_on_cable > 0 else 3.0
    if est_r > max_rope_r:
        return False, 0.0

    step_n = float(np.clip(est_r + 4.5, 4.0, max_rope_r + 6.0))

    lx = np.rint(cx_v + step_n * nx).astype(np.int32)
    ly = np.rint(cy_v + step_n * ny).astype(np.int32)
    rx = np.rint(cx_v - step_n * nx).astype(np.int32)
    ry = np.rint(cy_v - step_n * ny).astype(np.int32)

    lr_ok = (ly >= 0) & (ly < ch) & (lx >= 0) & (lx < cw) & (ry >= 0) & (ry < ch) & (rx >= 0) & (rx < cw)
    if int(np.count_nonzero(lr_ok)) < 5:
        return True, max(0.5, coverage)

    cx_ok = cx_v[lr_ok]
    cy_ok = cy_v[lr_ok]
    ocx = np.clip(np.rint(cx_ok[:, None] + _VALLEY_OFF_C[None, :] * nx).astype(np.int32), 0, cw - 1)
    ocy = np.clip(np.rint(cy_ok[:, None] + _VALLEY_OFF_C[None, :] * ny).astype(np.int32), 0, ch - 1)
    # Mínimo em micro-faixa central (±1.5 px normal) para resistir a brilho especular solar
    i_center = np.min(gray_crop[ocy, ocx], axis=1).astype(np.float32)
    i_left = gray_crop[ly[lr_ok], lx[lr_ok]].astype(np.float32)
    i_right = gray_crop[ry[lr_ok], rx[lr_ok]].astype(np.float32)

    med_left = float(np.median(i_left - i_center))
    med_right = float(np.median(i_right - i_center))

    min_side_diff = min(med_left, med_right)
    if min_side_diff < VALLEY_MIN_BILATERAL_DIFF:
        return False, 0.0

    contrast_boost = float(np.clip(1.0 + 0.055 * min_side_diff, 1.0, 3.8))
    return True, contrast_boost * (coverage ** 1.5)


def _refinar_eixo_ponderado_por_crista(clusters, dist_crop, gray_crop, x0_off, y0_off, min_len, max_rope_r):
    refined = []
    ch, cw = dist_crop.shape[:2]

    # Limita aos 10 clusters mais longos (top-5 entram no pareamento estéreo)
    if len(clusters) > 10:
        clusters = sorted(clusters, key=lambda cl: cl["total_len"], reverse=True)[:10]

    pad = RIDGE_CORRIDOR_HALF_PX + 2
    for cl in clusters:
        items = cl["items"]

        pts_local = []
        pts_ext = []
        bx0, by0, bx1, by1 = cw, ch, 0, 0
        for it in items:
            x1, y1, x2, y2 = it["segment_subpx"]
            lx1, ly1 = int(round(x1 - x0_off)), int(round(y1 - y0_off))
            lx2, ly2 = int(round(x2 - x0_off)), int(round(y2 - y0_off))
            pts_local.append((lx1, ly1, lx2, ly2))
            pts_ext.append((x1, y1))
            pts_ext.append((x2, y2))
            if lx1 < bx0: bx0 = lx1
            if lx2 < bx0: bx0 = lx2
            if lx1 > bx1: bx1 = lx1
            if lx2 > bx1: bx1 = lx2
            if ly1 < by0: by0 = ly1
            if ly2 < by0: by0 = ly2
            if ly1 > by1: by1 = ly1
            if ly2 > by1: by1 = ly2

        bx0 = max(0, bx0 - pad)
        by0 = max(0, by0 - pad)
        bx1 = min(cw, bx1 + pad + 1)
        by1 = min(ch, by1 + pad + 1)

        bw, bh = bx1 - bx0, by1 - by0
        if bw > 0 and bh > 0:
            corridor = np.zeros((bh, bw), dtype=np.uint8)
            for lx1, ly1, lx2, ly2 in pts_local:
                cv2.line(
                    corridor,
                    (lx1 - bx0, ly1 - by0),
                    (lx2 - bx0, ly2 - by0),
                    255,
                    thickness=RIDGE_CORRIDOR_HALF_PX * 2
                )
            sub_dist = dist_crop[by0:by1, bx0:bx1]
            valid_ridge_px = (corridor > 0) & (sub_dist >= MIN_ROPE_RADIUS_BASE) & (sub_dist <= max_rope_r)
            ys_l, xs_l = np.nonzero(valid_ridge_px)
        else:
            ys_l = xs_l = np.empty(0, dtype=np.intp)

        if len(xs_l) >= 15:
            d_clamped = np.clip(sub_dist[ys_l, xs_l].astype(np.float64), 1.0, max_rope_r)
            weights = d_clamped * d_clamped
            w_sum = float(np.sum(weights))
            xs_g = xs_l.astype(np.float64) + (x0_off + bx0)
            ys_g = ys_l.astype(np.float64) + (y0_off + by0)

            mx = float(np.sum(xs_g * weights) / w_sum)
            my = float(np.sum(ys_g * weights) / w_sum)

            dx = xs_g - mx
            dy = ys_g - my
            cov_xx = float(np.sum(weights * dx * dx) / w_sum)
            cov_yy = float(np.sum(weights * dy * dy) / w_sum)
            cov_xy = float(np.sum(weights * dx * dy) / w_sum)

            theta = 0.5 * np.arctan2(2.0 * cov_xy, cov_xx - cov_yy)
            vx = float(np.cos(theta))
            vy = float(np.sin(theta))

            proj_t = dx * vx + dy * vy
            n_t = len(proj_t)
            k_lo = max(0, int(0.01 * (n_t - 1)))
            k_hi = min(n_t - 1, int(0.99 * (n_t - 1)))
            part = np.partition(proj_t, (k_lo, k_hi))
            t_min = float(part[k_lo])
            t_max = float(part[k_hi])
        else:
            pts_arr = np.array(pts_ext, dtype=np.float64)
            mx, my = np.mean(pts_arr[:, 0]), np.mean(pts_arr[:, 1])
            ang_rad = np.radians(cl["bearing"])
            vx, vy = float(np.sin(ang_rad)), float(np.cos(ang_rad))
            proj_t = (pts_arr[:, 0] - mx) * vx + (pts_arr[:, 1] - my) * vy
            t_min, t_max = float(np.min(proj_t)), float(np.max(proj_t))

        fx1 = mx + t_min * vx
        fy1 = my + t_min * vy
        fx2 = mx + t_max * vx
        fy2 = my + t_max * vy

        # Usa o comprimento geométrico real do segmento refinado (evita inflar score
        # quando HoughLinesP emite múltiplos segmentos sobrepostos na mesma junta/borda).
        cand = _construir_candidata_de_segmento(fx1, fy1, fx2, fy2)
        if cand is None or cand["length"] < min_len:
            continue

        is_valley, contrast_boost = _validar_vale_bilateral(
            cand, gray_crop, dist_crop, x0_off, y0_off, max_rope_r
        )
        if not is_valley:
            continue

        cand["weight"] *= contrast_boost
        refined.append(cand)

    refined.sort(key=lambda item: item["weight"], reverse=True)
    return refined[:MAX_CANDIDATE_LINES]


def detectar_candidatas(rect, cx, cy, roi_radius, max_gap=42, prev_bearing=None):
    h, w = rect.shape[:2]
    scale_est = float(w) / 1280.0

    x0 = max(0, cx - roi_radius)
    x1 = min(w, cx + roi_radius)
    y0 = max(0, cy - roi_radius)
    y1 = min(h, cy + roi_radius)

    crop_bgr = rect[y0:y1, x0:x1]
    bin_crop, clahe_crop = _preprocessar_recorte(crop_bgr, scale=scale_est)

    circle_mask = np.zeros_like(bin_crop, dtype=np.uint8)
    cv2.circle(circle_mask, (cx - x0, cy - y0), max(5, roi_radius - 2), 255, -1)
    bin_crop = cv2.bitwise_and(bin_crop, bin_crop, mask=circle_mask)

    dist_crop = cv2.distanceTransform(bin_crop, cv2.DIST_L2, 3)

    max_rope_r = max(4.5, MAX_ROPE_RADIUS_BASE * max(scale_est, 0.45))
    bin_crop[dist_crop > max_rope_r] = 0
    dist_crop[dist_crop > max_rope_r] = 0.0

    dilated = cv2.dilate(dist_crop, np.ones((3, 3), dtype=np.uint8))
    ridge_crop = np.where(
        (dist_crop >= dilated - 0.15)
        & (dist_crop >= MIN_ROPE_RADIUS_BASE)
        & (dist_crop <= max_rope_r)
        & (circle_mask > 0),
        255,
        0
    ).astype(np.uint8)

    roi_bin_full = np.zeros((h, w), dtype=np.uint8)
    roi_bin_full[y0:y1, x0:x1] = bin_crop

    ridge_full = np.zeros((h, w), dtype=np.uint8)
    ridge_full[y0:y1, x0:x1] = ridge_crop

    roi_meta = {
        "x0": x0,
        "x1": x1,
        "y0": y0,
        "y1": y1,
        "dist_crop": dist_crop,
        "ridge_crop": ridge_crop,
        "clahe_crop": clahe_crop,
        "circle_mask": circle_mask,
        "max_rope_r": max_rope_r,
    }

    min_len = max(10, int(roi_radius * MIN_LINE_LENGTH_FACTOR))

    lines = cv2.HoughLinesP(
        ridge_crop,
        1,
        np.pi / 180,
        threshold=15,
        minLineLength=min_len,
        maxLineGap=max_gap
    )

    if lines is None or len(lines) == 0:
        detectar_candidatas.last_roi_meta = roi_meta
        return [], roi_bin_full, ridge_full

    raw_candidates = []
    for item in np.asarray(lines).reshape(-1, 4):
        lx1, ly1, lx2, ly2 = map(int, item)
        cand = _construir_candidata_de_segmento(
            lx1 + x0, ly1 + y0, lx2 + x0, ly2 + y0
        )
        if cand is not None and cand["length"] >= min_len:
            raw_candidates.append(cand)

    raw_candidates.sort(key=lambda item: item["length"], reverse=True)

    clusters = []
    for cand in raw_candidates:
        placed = False
        sx1, sy1, sx2, sy2 = cand["segment_subpx"]
        mx, my = cand["midpoint"]
        for cl in clusters:
            if _diff_angular_180(cand["bearing"], cl["bearing"]) <= CLUSTER_ANGLE_TOL_DEG:
                a, b, c = cl["ref_line"]
                d_mid = abs(a * mx + b * my + c)
                d_p1 = abs(a * sx1 + b * sy1 + c)
                d_p2 = abs(a * sx2 + b * sy2 + c)
                if d_mid <= CLUSTER_RHO_TOL_PX and max(d_p1, d_p2) <= (CLUSTER_RHO_TOL_PX * 1.5):
                    cl["items"].append(cand)
                    w_old = cl["total_len"]
                    w_new = cand["length"]
                    cl["bearing"] = _media_angular_180(cl["bearing"], cand["bearing"], w_old, w_new)
                    cl["total_len"] += w_new
                    placed = True
                    break
        if not placed:
            clusters.append({
                "bearing": cand["bearing"],
                "ref_line": cand["line"],
                "total_len": cand["length"],
                "items": [cand]
            })

    candidates = _refinar_eixo_ponderado_por_crista(
        clusters, dist_crop, clahe_crop, x0, y0, min_len, max_rope_r
    )

    if prev_bearing is not None and candidates:
        for c in candidates:
            ang_diff = _diff_angular_180(c["bearing"], prev_bearing)
            continuity_factor = 1.35 if ang_diff < 10.0 else (1.0 if ang_diff < 22.0 else 0.75)
            c["weight"] *= continuity_factor
        candidates.sort(key=lambda item: item["weight"], reverse=True)

    detectar_candidatas.last_roi_meta = roi_meta
    return candidates, roi_bin_full, ridge_full


def detectar_linha_mono(rect_l, cx, cy, roi_radius):
    global _prev_bearing_l
    candidates, roi_bin, _ = detectar_candidatas(
        rect_l,
        cx,
        cy,
        roi_radius,
        max_gap=35,
        prev_bearing=_prev_bearing_l
    )

    if not candidates:
        return None, None, None, roi_bin

    best = candidates[0]
    _prev_bearing_l = best["bearing"]

    return (
        best["bearing"],
        best["segment"],
        None,
        roi_bin
    )


# ===========================================================================
# ESTIMAÇÃO DE PROFUNDIDADE 1D SUBPIXEL COM FILTRAGEM ESPACIAL MAD
# ===========================================================================

def _centroide_subpixel_crista_1d(meta, y_global, x_est_global, half_win=SCANLINE_HALF_WIN_PX):
    dist_crop = meta["dist_crop"]
    x0, y0 = meta["x0"], meta["y0"]
    ch, cw = dist_crop.shape[:2]

    yl = int(round(y_global - y0))
    if yl < 0 or yl >= ch:
        return None

    xl_c = int(round(x_est_global - x0))
    xa = max(0, xl_c - half_win)
    xb = min(cw, xl_c + half_win + 1)
    if xb <= xa + 1:
        return None

    profile = dist_crop[yl, xa:xb]
    max_val = float(profile.max())
    if max_val < 0.8:
        return None

    mask = profile >= (0.4 * max_val)
    p_sel = profile[mask].astype(np.float64)
    weights = p_sel * p_sel
    w_sum = float(weights.sum())
    if w_sum <= 1e-6:
        return None

    idxs = np.flatnonzero(mask) + xa
    u_subpx_local = float(np.dot(idxs, weights) / w_sum)
    return float(x0 + u_subpx_local)


def _disparidade_para_distancia_3d(disp_px, left_cand, geometry):
    f_rect = geometry["f_rect"]
    baseline = geometry["baseline"]
    K1 = geometry["K1"]

    if disp_px is None or disp_px <= 0.5 or baseline <= 1e-5 or f_rect <= 1.0:
        return None

    z_depth = (f_rect * baseline) / float(disp_px)
    mx, my = left_cand["midpoint"]
    X = (mx - K1[0, 2]) * z_depth / f_rect
    Y = (my - K1[1, 2]) * z_depth / f_rect
    dist_3d = float(np.sqrt(X * X + Y * Y + z_depth * z_depth))

    if not (MIN_DISTANCE <= dist_3d <= MAX_DISTANCE):
        return None
    return dist_3d


def estimar_profundidade_scanline_1d(left_cand, right_cand, meta_l, meta_r, geometry):
    """
    Amostra scanlines horizontais, rejeita falhas de crista (sem fazer fallback
    para a reta inclinada bruta) e aplica o filtro espacial MAD + Consistência Linear
    + Média Aparada de `filtros_estatisticos.py`.
    """
    f_rect = geometry["f_rect"]
    baseline = geometry["baseline"]
    cx_offset = geometry.get("cx_offset", 0.0)

    if baseline <= 1e-5 or f_rect <= 1.0 or meta_l is None or meta_r is None:
        return None, None, None, []

    lx1, ly1, lx2, ly2 = left_cand["segment_subpx"]
    rx1, ry1, rx2, ry2 = right_cand["segment_subpx"]

    y_min = max(min(ly1, ly2), min(ry1, ry2))
    y_max = min(max(ly1, ly2), max(ry1, ry2))

    if (y_max - y_min) < 4.0 or abs(ly2 - ly1) < 4.0 or abs(ry2 - ry1) < 4.0:
        return None, None, None, []

    d_min_fg = max(1.0, (f_rect * baseline) / MAX_DISTANCE)
    d_max_fg = (f_rect * baseline) / MIN_DISTANCE

    ys = np.linspace(y_min, y_max, DISTANCE_SAMPLES)
    raw_samples = []

    use_1d_centroid = abs(left_cand["bearing"]) <= 72.0

    for y_val in ys:
        ul_line = lx1 + (y_val - ly1) * (lx2 - lx1) / (ly2 - ly1)
        ur_line = rx1 + (y_val - ry1) * (rx2 - rx1) / (ry2 - ry1)

        if use_1d_centroid:
            ul_sub = _centroide_subpixel_crista_1d(meta_l, y_val, ul_line)
            ur_sub = _centroide_subpixel_crista_1d(meta_r, y_val, ur_line)
            # Descarta scanlines onde a crista falhou em vez de usar ul_line/ur_line
            if ul_sub is None or ur_sub is None:
                continue
        else:
            ul_sub = ul_line
            ur_sub = ur_line

        disp_val = abs((ul_sub - ur_sub) - cx_offset)
        if d_min_fg <= disp_val <= d_max_fg:
            raw_samples.append((float(y_val), float(ul_sub), float(ur_sub), float(disp_val)))

    # Aplica o filtro estatístico espacial (MAD + Reta d(y) + Trimmed Mean 20-80%)
    best_disp, std_disp, clean_samples = filtrar_disparidades_espaciais(raw_samples)
    if best_disp is None:
        return None, None, None, raw_samples

    dist_3d = _disparidade_para_distancia_3d(best_disp, left_cand, geometry)
    return dist_3d, best_disp, std_disp, clean_samples


def estimar_profundidade_correlacao_subpixel(left_cand, meta_l, meta_r, geometry):
    if meta_l is None or meta_r is None or left_cand is None:
        return None, None

    f_rect = geometry["f_rect"]
    baseline = geometry["baseline"]
    cx_offset = geometry.get("cx_offset", 0.0)

    if baseline <= 1e-5 or f_rect <= 1.0:
        return None, None

    dist_l = np.clip(meta_l["dist_crop"] * 25.0, 0, 255).astype(np.uint8)
    dist_r = np.clip(meta_r["dist_crop"] * 25.0, 0, 255).astype(np.uint8)
    feat_l = cv2.addWeighted(meta_l["clahe_crop"], 0.45, dist_l, 0.55, 0)
    feat_r = cv2.addWeighted(meta_r["clahe_crop"], 0.45, dist_r, 0.55, 0)

    ch, cw = feat_l.shape[:2]
    x0_l, y0_l = meta_l["x0"], meta_l["y0"]
    x0_r, y0_r = meta_r["x0"], meta_r["y0"]

    lx1, ly1, lx2, ly2 = left_cand["segment_subpx"]
    ph_y, ph_x = 8, 10

    d_min_fg = max(1.0, (f_rect * baseline) / MAX_DISTANCE)
    d_max_fg = (f_rect * baseline) / MIN_DISTANCE

    subpx_disps = []

    for alpha in (0.15, 0.30, 0.45, 0.55, 0.70, 0.85):
        gx = lx1 + alpha * (lx2 - lx1)
        gy = ly1 + alpha * (ly2 - ly1)

        lx = int(round(gx - x0_l))
        ly = int(round(gy - y0_l))
        ry = int(round(gy - y0_r))

        if (ly - ph_y < 1) or (ly + ph_y + 1 >= ch - 1) or (lx - ph_x < 1) or (lx + ph_x + 1 >= cw - 1):
            continue
        if (ry - ph_y - 1 < 0) or (ry + ph_y + 2 >= feat_r.shape[0]):
            continue

        tpl = feat_l[ly - ph_y:ly + ph_y + 1, lx - ph_x:lx + ph_x + 1]
        strip = feat_r[ry - ph_y - 1:ry + ph_y + 2, :]

        if strip.shape[1] <= tpl.shape[1] + 2:
            continue

        res = cv2.matchTemplate(strip, tpl, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)
        if max_val < 0.42:
            continue

        pk_x = max_loc[0]
        pk_y = max_loc[1]

        delta_sub = 0.0
        if 0 < pk_x < (res.shape[1] - 1):
            c_left = float(res[pk_y, pk_x - 1])
            c_mid = float(res[pk_y, pk_x])
            c_right = float(res[pk_y, pk_x + 1])
            denom = 2.0 * (c_left - 2.0 * c_mid + c_right)
            if abs(denom) > 1e-6:
                delta_sub = float(np.clip((c_left - c_right) / denom, -0.5, 0.5))

        matched_x_global = x0_r + pk_x + delta_sub + ph_x
        disp_val = abs(float((gx - matched_x_global) - cx_offset))

        if d_min_fg <= disp_val <= d_max_fg:
            subpx_disps.append(disp_val)

    if not subpx_disps:
        return None, None

    med_disp = float(np.median(subpx_disps))
    dist_3d = _disparidade_para_distancia_3d(med_disp, left_cand, geometry)
    return dist_3d, med_disp


# ===========================================================================
# INTERSEÇÃO DE PLANOS 3D (AUXILIAR / TELEMETRIA DO PLANO)
# ===========================================================================

def plano_retroprojecao(line_2d, K, camera_center):
    normal = K.T @ line_2d
    norm = np.linalg.norm(normal)

    if norm < 1e-12:
        return None

    normal /= norm
    offset = float(np.dot(normal, camera_center))

    return normal, offset


def intersecao_planos(line_left, line_right, K1, K2, C1, C2):
    plane1 = plano_retroprojecao(line_left, K1, C1)
    plane2 = plano_retroprojecao(line_right, K2, C2)

    if plane1 is None or plane2 is None:
        return None

    n1, b1 = plane1
    n2, b2 = plane2

    direction = np.cross(n1, n2)
    plane_sine = float(np.linalg.norm(direction))

    if plane_sine < MIN_PLANE_SINE:
        return None

    direction /= plane_sine

    A = np.vstack((n1, n2))
    b = np.array([b1, b2], dtype=np.float64)

    X0, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)

    if rank < 2 or not np.all(np.isfinite(X0)):
        return None

    return X0, direction, plane_sine


def parametro_reta_por_raio(pixel, K, camera_center, X0, direction):
    pixel_h = np.array([pixel[0], pixel[1], 1.0], dtype=np.float64)
    ray = np.linalg.solve(K, pixel_h)
    ray_norm = np.linalg.norm(ray)

    if ray_norm < 1e-12:
        return None, "raio_invalido", None

    ray /= ray_norm

    A = np.column_stack((ray, -direction))
    rhs = X0 - camera_center

    solution, _, rank, _ = np.linalg.lstsq(A, rhs, rcond=None)
    if rank < 2:
        return None, "rank_invalido", None

    ray_distance, t = solution
    point_ray = camera_center + ray_distance * ray
    point_line = X0 + t * direction
    residual = float(np.linalg.norm(point_ray - point_line))

    if ray_distance <= MIN_RAY_DEPTH:
        return None, "raio_tras_camera", {
            "depth": float(ray_distance),
            "t": float(t),
            "residual": residual
        }

    return float(t), "valido", {
        "depth": float(ray_distance),
        "t": float(t),
        "residual": residual
    }


def intervalo_segmento(candidate, K, camera_center, X0, direction):
    x1, y1, x2, y2 = candidate.get("segment_subpx", candidate["segment"])
    t1, reason1, info1 = parametro_reta_por_raio((x1, y1), K, camera_center, X0, direction)
    t2, reason2, info2 = parametro_reta_por_raio((x2, y2), K, camera_center, X0, direction)

    if t1 is None:
        return None, {"endpoint": "inicio", "reason": reason1, "info": info1}
    if t2 is None:
        return None, {"endpoint": "fim", "reason": reason2, "info": info2}

    return (min(t1, t2), max(t1, t2)), None


def reconstruir_par(left, right, geometry):
    K1 = geometry["K1"]
    K2 = geometry["K2"]
    C1 = geometry["C1"]
    C2 = geometry["C2"]

    plane1 = plano_retroprojecao(left["line"], K1, C1)
    plane2 = plano_retroprojecao(right["line"], K2, C2)

    if plane1 is None or plane2 is None:
        return None, "planos_invalidos"

    n1, b1 = plane1
    n2, b2 = plane2

    direction = np.cross(n1, n2)
    plane_sine = float(np.linalg.norm(direction))

    if plane_sine < MIN_PLANE_SINE:
        return None, "planos_paralelos"

    direction /= plane_sine

    A = np.vstack((n1, n2))
    b = np.array([b1, b2], dtype=np.float64)

    X0, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank < 2 or not np.all(np.isfinite(X0)):
        return None, "intersecao_invalida"

    interval1, _ = intervalo_segmento(left, K1, C1, X0, direction)
    if interval1 is None:
        return None, "raios_esquerda"

    interval2, _ = intervalo_segmento(right, K2, C2, X0, direction)
    if interval2 is None:
        return None, "raios_direita"

    t_min = max(interval1[0], interval2[0])
    t_max = min(interval1[1], interval2[1])
    common_length = t_max - t_min

    if common_length <= 0:
        return None, "sem_sobreposicao_3d"
    if common_length < MIN_COMMON_SEGMENT_LENGTH:
        return None, "trecho_3d_curto"

    ts = np.linspace(t_min, t_max, DISTANCE_SAMPLES)
    points = X0[None, :] + ts[:, None] * direction[None, :]
    distances = np.linalg.norm(points - C1[None, :], axis=1)

    if not np.all(np.isfinite(distances)):
        return None, "distancia_invalida"

    mean_distance = float(np.mean(distances))
    if not (MIN_DISTANCE <= mean_distance <= MAX_DISTANCE):
        return None, "fora_do_alcance"

    return {
        "X0": X0,
        "direction": direction,
        "points": points,
        "distance": mean_distance,
        "common_length": common_length,
        "plane_sine": plane_sine,
        "interval": (t_min, t_max),
        "left": left,
        "right": right
    }, "valido"


# ===========================================================================
# PAINEL DA 3ª LINHA DO GRID: MAPA DA CRISTA + GRÁFICO SUBPIXEL 1D + KALMAN
# ===========================================================================

def gerar_painel_subpixel_roi(
    rect_l,
    meta_l,
    cx,
    cy,
    roi_radius,
    left_cand=None,
    scan_dist=None,
    corr_dist=None,
    best_disp=None,
    filtered_disp=None,
    std_disp=None,
    final_dist=None,
    scan_samples=None,
    delta_u=0.0
):
    h, w = rect_l.shape[:2]
    panel_w = w * 2
    panel = np.full((h, panel_w, 3), 18, dtype=np.uint8)

    if meta_l is None:
        return panel

    dist_crop = meta_l["dist_crop"]
    if dist_crop is None or dist_crop.size == 0:
        return panel
    circle_mask = meta_l["circle_mask"]
    x0, x1 = meta_l["x0"], meta_l["x1"]
    y0, y1 = meta_l["y0"], meta_l["y1"]

    max_d = max(float(dist_crop.max()), 2.0)
    dist_u8 = cv2.convertScaleAbs(dist_crop, alpha=255.0 / max_d)
    colormap = getattr(cv2, "COLORMAP_TURBO", cv2.COLORMAP_JET)
    color_crop = cv2.applyColorMap(dist_u8, colormap)

    context_view = cv2.convertScaleAbs(rect_l, alpha=0.35)
    roi_slice = context_view[y0:y1, x0:x1]
    roi_slice[circle_mask > 0] = (22, 22, 22)
    valid_mask = ((dist_crop >= 0.5) & (circle_mask > 0)).astype(np.uint8) * 255
    cv2.copyTo(color_crop, valid_mask, roi_slice)

    cv2.circle(context_view, (cx, cy), roi_radius, (0, 255, 255), 2)
    if left_cand is not None:
        lx1, ly1, lx2, ly2 = left_cand["segment"]
        cv2.line(context_view, (lx1, ly1), (lx2, ly2), (0, 255, 0), 2)

    if scan_samples:
        for y_s, ul_s, _, _ in scan_samples:
            cv2.circle(context_view, (int(round(ul_s)), int(round(y_s))), 2, (255, 255, 255), -1)

    panel[0:h, 0:w] = context_view

    plot_w = min(260, max(140, w // 2))
    plot_h = max(80, h - 40)
    px0 = w + 15
    py0 = 20
    cv2.rectangle(panel, (px0, py0), (px0 + plot_w, py0 + plot_h), (32, 32, 32), -1)
    cv2.rectangle(panel, (px0, py0), (px0 + plot_w, py0 + plot_h), (90, 90, 90), 1)

    ref_center = filtered_disp if filtered_disp is not None else best_disp
    if scan_samples and ref_center is not None:
        d_min_plot = max(0.0, ref_center - 12.0)
        d_max_plot = ref_center + 12.0
        x_ref = int(px0 + 0.5 * plot_w)
        cv2.line(panel, (x_ref, py0), (x_ref, py0 + plot_h), (0, 255, 0), 1)

        prev_pt = None
        for y_s, _, _, d_s in scan_samples:
            rel_y = (y_s - y0) / max(float(y1 - y0), 1.0)
            rel_x = (d_s - d_min_plot) / max(d_max_plot - d_min_plot, 1e-3)
            gx = int(np.clip(px0 + rel_x * plot_w, px0 + 2, px0 + plot_w - 2))
            gy = int(np.clip(py0 + rel_y * plot_h, py0 + 2, py0 + plot_h - 2))
            cv2.circle(panel, (gx, gy), 3, (0, 220, 255), -1)
            if prev_pt is not None:
                cv2.line(panel, prev_pt, (gx, gy), (0, 160, 255), 1)
            prev_pt = (gx, gy)

    cv2.putText(
        panel,
        "Inliers MAD(y)",
        (px0 + 8, py0 + 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (0, 255, 255),
        1
    )

    x_txt = px0 + plot_w + 20
    if x_txt < panel_w - 60:
        f_scale = max(0.44, h / 650.0)
        std_txt = f" (std {std_disp:.2f}px)" if std_disp is not None else ""
        disp_raw_str = f"Disp. MAD: {best_disp:.2f} px{std_txt}" if best_disp is not None else "Disp. MAD: --"
        disp_kal_str = f"Disp. Hampel+Kalman: {filtered_disp:.2f} px" if filtered_disp is not None else "Disp. Kalman: --"
        conv_str = f"Toe-In Digital: {DIGITAL_CONVERGENCE_DIST_M:.2f}m ({delta_u:+.1f}px/cam)"
        z_scan_str = f"Z Bruto (1D): {scan_dist:.2f} m" if scan_dist is not None else "Z Bruto (1D): --"
        z_fin_str = f"D Filtrada (Kalman): {final_dist:.2f} m" if (final_dist is not None and final_dist > 0) else "D Filtrada: --"

        cv2.putText(panel, "HAMPEL + KALMAN 1D (EM DISPARIDADE)", (x_txt, py0 + 22), cv2.FONT_HERSHEY_SIMPLEX, f_scale, (0, 255, 255), 2)
        cv2.putText(panel, conv_str, (x_txt, py0 + 48), cv2.FONT_HERSHEY_SIMPLEX, f_scale * 0.9, (200, 200, 255), 1)
        cv2.putText(panel, disp_raw_str, (x_txt, py0 + 76), cv2.FONT_HERSHEY_SIMPLEX, f_scale, (255, 255, 255), 1)
        cv2.putText(panel, disp_kal_str, (x_txt, py0 + 104), cv2.FONT_HERSHEY_SIMPLEX, f_scale, (0, 255, 200), 2)
        cv2.putText(panel, z_scan_str, (x_txt, py0 + 132), cv2.FONT_HERSHEY_SIMPLEX, f_scale, (180, 255, 180), 1)
        cv2.putText(panel, z_fin_str, (x_txt, py0 + 164), cv2.FONT_HERSHEY_SIMPLEX, f_scale * 1.05, (0, 255, 0), 2)

    cv2.putText(
        panel,
        "Crista 1D Subpixel + Filtro Estatistico Hampel/Kalman",
        (15, h - 15),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (0, 255, 255),
        2
    )

    return panel


# ===========================================================================
# PIPELINE INTEGRADO (CRISTA 1D + HAMPEL + KALMAN NO ESPAÇO DE DISPARIDADE)
# ===========================================================================

def detectar_e_reconstruir(
    rect_l,
    rect_r,
    geometry,
    cx,
    cy,
    roi_radius,
    scale=1.0
):
    global _prev_bearing_l, _prev_bearing_r, _last_valid_distance

    left_candidates, roi_left, edges_left = detectar_candidatas(
        rect_l, cx, cy, roi_radius, prev_bearing=_prev_bearing_l
    )
    meta_l = getattr(detectar_candidatas, "last_roi_meta", None)

    right_candidates, roi_right, edges_right = detectar_candidatas(
        rect_r, cx, cy, roi_radius, prev_bearing=_prev_bearing_r
    )
    meta_r = getattr(detectar_candidatas, "last_roi_meta", None)

    best_result = None
    fallback_result = None
    pares_testados = 0
    pares_validos = 0

    if left_candidates and right_candidates:
        for left in left_candidates[:5]:
            for right in right_candidates[:5]:
                diff_ang = _diff_angular_180(left["bearing"], right["bearing"])
                if diff_ang > 18.0:
                    continue

                pares_testados += 1
                mean_angle = _media_angular_180(
                    left["bearing"], right["bearing"], left["weight"], right["weight"]
                )

                # 1. Estimador Principal: Centroide 1D Subpixel com filtro espacial MAD
                scan_dist, scan_disp, scan_std, scan_samples = estimar_profundidade_scanline_1d(
                    left, right, meta_l, meta_r, geometry
                )

                # 2. Estimadores Secundários (lazy: só rodam se o estimador 1D principal falhar,
                #    poupando dezenas de matchTemplate/lstsq por frame sem perda de acurácia)
                corr_dist, corr_disp = (None, None)
                plane_res = None
                plane_sine = 0.0
                if scan_disp is None:
                    corr_dist, corr_disp = estimar_profundidade_correlacao_subpixel(
                        left, meta_l, meta_r, geometry
                    )
                    if corr_disp is None:
                        plane_res, _ = reconstruir_par(left, right, geometry)
                        plane_sine = plane_res["plane_sine"] if plane_res is not None else 0.0

                # Combina a força das duas vistas penalizando pares assimétricos (cabo grande + ruído pequeno)
                # e exigindo coerência angular entre esquerda e direita.
                w_l = float(left["weight"])
                w_r = float(right["weight"])
                pair_strength = 0.4 * (w_l + w_r) + 1.2 * float(np.sqrt(max(w_l * w_r, 0.0)))
                ang_coherence = 1.0 / (1.0 + (diff_ang / 5.0) ** 2)
                score = pair_strength * ang_coherence

                # Seleciona a disparidade bruta do frame sem contaminar scan_disp com estimadores mais ruidosos
                if scan_disp is not None:
                    frame_disp_raw = scan_disp
                    frame_std = scan_std if scan_std is not None else 0.4
                    raw_distance = scan_dist
                    # Normaliza std pela inclinação da reta (retas próximas da horizontal amplificam jitter em X)
                    eff_std = frame_std * max(abs(float(np.cos(np.radians(mean_angle)))), 0.35)
                    disp_coherence = 1.0 / (1.0 + (eff_std / 4.5) ** 2)
                    # Desempate suave a favor do cabo em primeiro plano (vs juntas de piso distantes)
                    fg_boost = (1.0 + 0.30 / max(raw_distance, 0.70)) if raw_distance is not None else 1.0
                    score *= 1.40 * disp_coherence * fg_boost
                elif corr_disp is not None:
                    frame_disp_raw = corr_disp
                    frame_std = 0.9
                    raw_distance = corr_dist
                    # Correlação 1D só tem peso cheio quando o cabo é quase horizontal (>72°);
                    # caso contrário, se a crista 1D não casou, aplica penalidade para evitar falso positivo em pisos/folhas.
                    score *= 1.05 if abs(mean_angle) > 72.0 else 0.55
                elif plane_res is not None and plane_sine > 0.08:
                    # Converte a distância dos planos em disparidade equivalente para alimentar o Kalman
                    frame_disp_raw = (geometry["f_rect"] * geometry["baseline"]) / plane_res["distance"]
                    frame_std = 1.5
                    raw_distance = plane_res["distance"]
                else:
                    frame_disp_raw = None
                    frame_std = None
                    raw_distance = None

                if fallback_result is None or score > fallback_result["score"]:
                    fallback_result = {
                        "left": left,
                        "right": right,
                        "bearing": mean_angle,
                        "angle": mean_angle,
                        "distance": _last_valid_distance if _last_valid_distance > 0 else -1.0,
                        "plane_sine": plane_sine,
                        "score": score,
                        "scan_dist": scan_dist,
                        "corr_dist": corr_dist,
                        "best_disp": frame_disp_raw,
                        "filtered_disp": _disp_kalman_filter.d_est,
                        "std_disp": frame_std,
                        "scan_samples": scan_samples,
                    }

                if frame_disp_raw is None or raw_distance is None:
                    continue

                pares_validos += 1

                candidate_result = {
                    "left": left,
                    "right": right,
                    "bearing": mean_angle,
                    "angle": mean_angle,
                    "distance": raw_distance,
                    "plane_sine": plane_sine,
                    "score": score,
                    "scan_dist": scan_dist,
                    "corr_dist": corr_dist,
                    "best_disp": frame_disp_raw,
                    "filtered_disp": frame_disp_raw,
                    "std_disp": frame_std,
                    "scan_samples": scan_samples,
                }

                if best_result is None or candidate_result["score"] > best_result["score"]:
                    best_result = candidate_result

    final_output = best_result if best_result is not None else fallback_result

    if final_output is not None:
        _prev_bearing_l = final_output["left"]["bearing"]
        _prev_bearing_r = final_output["right"]["bearing"]

        # 1. Filtragem Circular de Ângulo (Bearing)
        smooth_bearing = _angle_filter.update(final_output["bearing"])
        if smooth_bearing is not None:
            final_output["bearing"] = smooth_bearing
            final_output["angle"] = smooth_bearing

        # 2. Filtragem Temporal Hampel + Kalman 1D no espaço de Disparidade
        d_raw_frame = final_output.get("best_disp")
        std_frame = final_output.get("std_disp", 0.5)
        d_kalman = _disp_kalman_filter.update(d_raw_frame, std_spatial=std_frame)
        final_output["filtered_disp"] = d_kalman

        if d_kalman is not None and d_kalman > 0.5:
            filt_dist = _disparidade_para_distancia_3d(
                d_kalman, final_output["left"], geometry
            )
            if filt_dist is not None:
                final_output["distance"] = filt_dist
                _last_valid_distance = filt_dist
            elif _last_valid_distance > 0:
                final_output["distance"] = _last_valid_distance
        elif _last_valid_distance > 0:
            final_output["distance"] = _last_valid_distance
    else:
        # Atualiza contador de perda de detecção no filtro
        _disp_kalman_filter.update(None)

    chosen_left = final_output["left"] if final_output is not None else (
        left_candidates[0] if left_candidates else None
    )

    panel = gerar_painel_subpixel_roi(
        rect_l,
        meta_l,
        cx,
        cy,
        roi_radius,
        left_cand=chosen_left,
        scan_dist=final_output.get("scan_dist") if final_output else None,
        corr_dist=final_output.get("corr_dist") if final_output else None,
        best_disp=final_output.get("best_disp") if final_output else None,
        filtered_disp=final_output.get("filtered_disp") if final_output else None,
        std_disp=final_output.get("std_disp") if final_output else None,
        final_dist=final_output.get("distance") if final_output else None,
        scan_samples=final_output.get("scan_samples") if final_output else None,
        delta_u=geometry.get("delta_u", 0.0),
    )

    if final_output is not None:
        final_output["sgbm_panel"] = panel
    detectar_e_reconstruir.last_sgbm_panel = panel

    detectar_e_reconstruir.debug = {
        "candidatas_esquerda": len(left_candidates),
        "candidatas_direita": len(right_candidates),
        "pares_testados": pares_testados,
        "pares_validos": pares_validos
    }

    return (
        final_output,
        roi_left,
        roi_right,
        edges_left,
        edges_right
    )


# ===========================================================================
# VISUALIZAÇÃO DA RECONSTRUÇÃO
# ===========================================================================

def desenhar_segmento(frame, candidate, color=(0, 255, 0), thickness=3):
    if candidate is None:
        return

    x1, y1, x2, y2 = candidate["segment"]
    cv2.line(frame, (x1, y1), (x2, y2), color, thickness)


# ===========================================================================
# SCALE MANAGER
# ===========================================================================

SCALES = {
    ord("1"): 1.00,
    ord("2"): 0.75,
    ord("3"): 0.50,
    ord("4"): 0.25
}


class ScaleManager:
    def __init__(
        self,
        cmtx0,
        dist0,
        cmtx1,
        dist1,
        R_rel,
        T_rel,
        base_w,
        base_h
    ):
        self.cmtx0 = cmtx0
        self.dist0 = dist0
        self.cmtx1 = cmtx1
        self.dist1 = dist1
        self.R_rel = R_rel
        self.T_rel = T_rel
        self.base_w = base_w
        self.base_h = base_h

        self._cache = {}
        self.current = 1.0

        for scale in SCALES.values():
            self._build(scale)

    def _build(self, scale):
        if scale in self._cache:
            return

        w = max(2, int(self.base_w * scale))
        h = max(2, int(self.base_h * scale))

        w -= w % 2
        h -= h % 2

        size = (w, h)

        cm0 = scale_intrinsics(self.cmtx0, scale)
        cm1 = scale_intrinsics(self.cmtx1, scale)

        geometry = build_rectification(
            cm0,
            self.dist0,
            cm1,
            self.dist1,
            self.R_rel,
            self.T_rel,
            size,
            scale=scale
        )

        self._cache[scale] = {
            "geometry": geometry,
            "size": size
        }

    def set(self, scale):
        if scale != self.current:
            # Ao mudar de escala de imagem (ex: tecla 1, 2, 3, 4), a disparidade em pixels
            # muda proporcionalmente: reseta o filtro para convergir instantaneamente na nova escala.
            _disp_kalman_filter.reset()
        self.current = scale

    def get(self):
        return self._cache[self.current]


# ===========================================================================
# HUD
# ===========================================================================

def draw_mini_hud(frame, fps, stats_str, stats_color, visao_ativa=True):
    h, w = frame.shape[:2]
    cell_h = (h / 3.0) if h > w else float(h)
    s = max(0.55, cell_h / 720.0)

    margem = max(8, int(10 * s))
    linha1 = margem + int(16 * s)
    linha2 = linha1 + int(24 * s)
    linha3 = linha2 + int(24 * s)

    altura_hud = linha3 + margem

    cv2.rectangle(
        frame,
        (0, 0),
        (min(w, 1250), altura_hud),
        (0, 0, 0),
        -1
    )

    fonte = max(0.38, 0.48 * s)
    espessura = max(1, int(s))

    vis_tag = (
        "[ENVIO ANGULO ON ('v')]"
        if visao_ativa
        else "[ENVIO ANGULO PAUSADO ('v')]"
    )

    vis_cor = (
        (0, 255, 200)
        if visao_ativa
        else (120, 120, 255)
    )

    cv2.putText(
        frame,
        f"FPS: {fps:.1f} | {vis_tag} | {stats_str}",
        (10, linha1),
        cv2.FONT_HERSHEY_SIMPLEX,
        fonte,
        vis_cor,
        espessura
    )

    yaw_on = bool(telemetria_dados.get("yaw_ativo", 1))
    yaw_tag = "ON" if yaw_on else "OFF ('y')"

    str_motores = (
        f"STM32 -> Yaw: {telemetria_dados['yaw']:+.1f}° [{yaw_tag}] | "
        f"GiroZ: {telemetria_dados['rate_z']:+.1f}°/s | "
        f"BF: {telemetria_dados['pwm_bf']} | "
        f"AS: {telemetria_dados['pwm_as']} | "
        f"TR: {telemetria_dados.get('pwm_tr', 1500)} | "
        f"Erro: {telemetria_dados['erro']:+.1f}°"
    )

    cv2.putText(
        frame,
        str_motores,
        (10, linha2),
        cv2.FONT_HERSHEY_SIMPLEX,
        fonte * 0.95,
        (255, 160, 50),
        espessura
    )

    swing_on = bool(telemetria_dados.get("swing_ativo", 0))
    status_sw = "ATIVO" if swing_on else "DESLIGADO ('b')"
    cor_sw = (0, 255, 0) if swing_on else (100, 100, 255)

    d_val = telemetria_dados.get("D", -1.0)
    d_txt = (
        f"{d_val:.2f}m"
        if d_val is not None and d_val >= 0
        else "sem visao"
    )

    str_pendulo = (
        f"Anti-Balanco: [{status_sw}] | "
        f"Theta: {telemetria_dados.get('theta', 0.0):.2f}° | "
        f"L: {telemetria_dados.get('L', 1.0):.2f}m | "
        f"D: {d_txt}"
    )

    cv2.putText(
        frame,
        str_pendulo,
        (10, linha3),
        cv2.FONT_HERSHEY_SIMPLEX,
        fonte * 0.95,
        cor_sw,
        espessura
    )

    return altura_hud
