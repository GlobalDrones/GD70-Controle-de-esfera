import serial_communication
from video_streamer import *
from serial_communication import *
from camera_and_image_manipulation import *
from configs import *
from pwm_input import iniciar_pwm_control
from calibration_manager import CalibrationManager
from raw_recorder import RawCameraRecorder

# Teclas que vao diretamente para o STM32.
TECLAS_STM = set("wsxadcekypzt0F")

# Controle de transmissão de ângulo pela visão.
visao_atualiza_angulo = True

# Gerenciador de persistência da calibração da MPU (salva em Raspberry/mpu_calib.json)
calib_manager = CalibrationManager()
calib_manager.bind_serial(
    write_fn=lambda frame: send_cmd_serial(frame.rstrip("\r\n"), verbose=False),
    encode_bytes=False,
)
_orig_processar_telemetria = serial_communication.processar_linha_telemetria

def _processar_linha_com_calib(linha: str) -> None:
    if calib_manager.handle_serial_line(linha):
        return
    _orig_processar_telemetria(linha)

serial_communication.processar_linha_telemetria = _processar_linha_com_calib

# Inicializa a thread de telemetria (usa auto-reconexao mesmo se arduino iniciar None).
threading.Thread(
    target=thread_leitura_telemetria,
    daemon=True
).start()


ROI_RADIUS_BASE = 300
# ===========================================================================
# MAIN
# ===========================================================================

def main():
    global visao_atualiza_angulo, GUI_ENABLED

    # Envia Raspberry/mpu_calib.json para o STM32 em background (se existir)
    calib_manager.start_sync_thread(
        write_fn=lambda frame: send_cmd_serial(frame.rstrip("\r\n"), verbose=False),
        encode_bytes=False,
        boot_delay=0.3,
        ack_timeout=1.5,
        retries=8,
    )

    # Inicia imediatamente controle via rádio RC e gravador RAW — independentes das câmeras!
    # Mesmo que nenhuma câmera esteja conectada, STM32, bridge HTTP/SSE/TCP, supervisório
    # e rádio RC (incluindo parada geral 'k' e corte 'F') permanecem 100% operacionais.
    try:
        iniciar_pwm_control()
    except Exception as exc:
        print(f"[AVISO] Radio RC (PWM GPIO) indisponivel: {exc} — controle HTTP/Serial segue ativo.")

    rec_dir = os.environ.get("ESFERA_REC_DIR") or None
    auto_rec = os.environ.get("ESFERA_AUTO_REC", "0").strip().lower() in ("1", "true", "yes", "on")
    for idx_arg, arg in enumerate(sys.argv[1:]):
        if arg == "--rec":
            auto_rec = True
        elif arg == "--rec-dir" and (idx_arg + 2) < len(sys.argv):
            rec_dir = sys.argv[idx_arg + 2]

    recorder = RawCameraRecorder(base_dir=rec_dir, nominal_fps=20.0)

    def _handle_record_action(action: str, label: str = "") -> dict:
        if action == "start":
            return recorder.start(label=label)
        if action == "stop":
            return recorder.stop()
        if action == "toggle":
            return recorder.toggle()
        return recorder.get_status()

    bridge.on_record_action = _handle_record_action
    if auto_rec:
        recorder.start(label="auto")

    cmtx0, dist0, cmtx1, dist1, R_rel, T_rel = load_params()

    scale_mgr = ScaleManager(
        cmtx0,
        dist0,
        cmtx1,
        dist1,
        R_rel,
        T_rel,
        FRAME_W,
        FRAME_H
    )
    scale_key = ord("3")
    scale_mgr.set(SCALES[scale_key])

    cam0 = AsyncCamera(
        CAM0_ID,
        "cam0-esq",
        FRAME_W,
        FRAME_H
    )

    cam1 = AsyncCamera(
        CAM1_ID,
        "cam1-dir",
        FRAME_W,
        FRAME_H
    )

    ok0 = cam0.start()
    ok1 = cam1.start()

    if ok0 and ok1:
        print("[OK] Ambas as cameras conectadas (modo ESTEREO).")
    elif ok0 or ok1:
        viva = cam0.name if ok0 else cam1.name
        print(f"[AVISO] Apenas {viva} abriu (modo MONO; outra camera tentara reconectar em background).")
    else:
        print(
            "[AVISO] Nenhuma camera abriu no boot — operando em modo SEM CAMERA "
            "(STM32, bridge :8080/:9999, supervisorio e radio RC 100% ativos; "
            "reconexao automatica das cameras em background)."
        )

    # Aguarda brevemente (ate 2 s) o primeiro frame apenas se alguma camera ja abriu; nunca aborta.
    if ok0 or ok1:
        t_wait = time.time() + 2.0
        while time.time() < t_wait:
            if (ok0 and cam0.read() is not None) or (ok1 and cam1.read() is not None):
                break
            time.sleep(0.05)

    print("[OK] Loop de tempo real iniciado!")

    if GUI_ENABLED:
        try:
            cv2.namedWindow(
                "Stereo Reconstrucao 3D",
                cv2.WINDOW_NORMAL
            )

        except Exception as e:
            print(
                f"[AVISO] Nao foi possivel abrir janela OpenCV: {e}. "
                "Desativando GUI local."
            )

            GUI_ENABLED = False

    if not GUI_ENABLED:
        print(
            "[INFO] GUI local desativada (headless): "
            "stream ativo em http://<IP>:8080/supervisorio_esfera.html"
        )

    gui_period = 1.0 / max(GUI_MAX_FPS, 0.1)

    # =========================================================================
    # LOOP PRINCIPAL (try/finally garante flush da gravação RAW no Ctrl+C)
    # =========================================================================

    try:
        _run_main_loop(
            cam0, cam1, scale_mgr,
            recorder, scale_key, gui_period
        )
    except KeyboardInterrupt:
        print("\n[INFO] Interrupcao recebida (Ctrl+C). Encerrando com seguranca...")
    finally:
        recorder.stop()
        bridge.on_record_action = None

        cam0.stop()
        cam1.stop()

        if arduino is not None:
            try:
                arduino.close()
            except Exception:
                pass

        if GUI_ENABLED:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

        print("[OK] Encerrado graciosamente")


def _criar_frame_sem_camera(w=640, h=360):
    """Frame informativo para /api/video quando ambas as câmeras estão fora do ar."""
    img = np.full((h, w, 3), 18, dtype=np.uint8)
    cv2.rectangle(img, (18, 95), (w - 18, h - 35), (30, 30, 70), -1)
    cv2.rectangle(img, (18, 95), (w - 18, h - 35), (0, 140, 255), 2)
    cv2.putText(
        img, "SEM SINAL DAS CAMERAS (RECONECTANDO...)",
        (36, 155), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 180, 255), 2
    )
    cv2.putText(
        img, "STM32, Telemetria, Bridge, Radio RC e Controle Manual",
        (36, 200), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (180, 255, 180), 1
    )
    cv2.putText(
        img, "permanecem 100% ATIVOS. Visao retomara automaticamente.",
        (36, 232), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (180, 255, 180), 1
    )
    cv2.putText(
        img, "Dica: use Heading MANUAL (H2) ou OFF (H0) enquanto sem video.",
        (36, 280), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (200, 200, 220), 1
    )
    return img


def _run_main_loop(
    cam0, cam1, scale_mgr,
    recorder, scale_key, gui_period
):
    global visao_atualiza_angulo, GUI_ENABLED
    fps = 0.0
    t_last = time.time()
    t_debug_last = 0.0
    t_gui_last = 0.0
    t_err_last = 0.0
    historico_angulos = deque(maxlen=1)
    media_angulo = 0
    ultimo_modo_visao = None

    while True:

        stats_str = "SEM LINHA 3D VALIDA"
        stats_color = (255, 255, 0)

        f0 = cam0.read()
        f1 = cam1.read()

        if f0 is not None and f1 is not None:
            modo_atual = "ESTEREO"
        elif f0 is not None or f1 is not None:
            modo_atual = "MONO"
        else:
            modo_atual = "SEM_CAMERAS"

        if modo_atual != ultimo_modo_visao:
            print(f"[VISAO] Modo alterado: {ultimo_modo_visao or 'INIT'} -> {modo_atual}")
            ultimo_modo_visao = modo_atual

        # =====================================================================
        # MODO DEGRADADO SEGURO: 0 CAMERAS (CONTROLE/STM32/BRIDGE SEGUEM ATIVOS)
        # =====================================================================

        if modo_atual == "SEM_CAMERAS":
            display = _criar_frame_sem_camera(640, 360)
            stats_str = "SEM CAMERAS | RECONECTANDO | CONTROLE STM32 ATIVO"
            stats_color = (0, 140, 255)
            fps = 0.0
            time.sleep(0.18)

        # =====================================================================
        # MODO MONO DINAMICO (1 CAMERA ATIVA: FALLBACK AUTOMATICO SEM QUEDA)
        # =====================================================================

        elif modo_atual == "MONO":

            cam_ativa = cam0 if f0 is not None else cam1
            f_mono = f0 if f0 is not None else f1

            # Grava apenas a entrada crua da câmera ativa (antes de resize/detecção/overlays)
            if recorder.is_recording:
                recorder.submit(f_mono, None, telemetry=telemetria_dados)

            escala = SCALES[scale_key]

            out_size = (
                max(2, int(FRAME_W * escala)),
                max(2, int(FRAME_H * escala))
            )

            try:
                if (f_mono.shape[1], f_mono.shape[0]) != out_size:
                    f_mono = cv2.resize(
                        f_mono,
                        out_size,
                        interpolation=cv2.INTER_AREA
                    )

                rect_l = f_mono
                hough_vis = rect_l.copy()

                cx = out_size[0] // 2
                cy = out_size[1] // 2

                roi_radius = int(ROI_RADIUS_BASE * escala)

                angulo, linha, dist_alvo, _ = detectar_linha_mono(
                    rect_l,
                    cx,
                    cy,
                    roi_radius
                )

                if angulo is not None:

                    historico_angulos.append(angulo)

                    media_angulo = int(
                        sum(historico_angulos)
                        / len(historico_angulos)
                    )

                    stats_str = (
                        f"ALVO MONO ({cam_ativa.name}) | "
                        f"Bearing: {angulo:+.1f} deg | "
                        f"SEM DISTANCIA"
                    )

                    stats_color = (0, 255, 0)

                    x1, y1, x2, y2 = linha

                    cv2.line(
                        hough_vis,
                        (x1, y1),
                        (x2, y2),
                        (0, 255, 0),
                        3
                    )

                    if visao_atualiza_angulo:
                        send_ang_serial(media_angulo, -1.0)
                else:
                    stats_str = f"MODO MONO ({cam_ativa.name}) | SEM LINHA"
                    stats_color = (0, 200, 255)

                cv2.circle(
                    hough_vis,
                    (cx, cy),
                    roi_radius,
                    (0, 255, 255),
                    2
                )

                cv2.putText(
                    hough_vis,
                    f"Cam {cam_ativa.name} (MONO — outra reconectando)",
                    (10, out_size[1] - 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                display = hough_vis
            except Exception as exc:
                now_e = time.time()
                if now_e - t_err_last >= 2.0:
                    print(f"[AVISO VISAO MONO] Erro no quadro (ignorado com seguranca): {exc}")
                    t_err_last = now_e
                display = _criar_frame_sem_camera(640, 360)
                stats_str = "ERRO TRANSITORIO NA VISAO MONO | STM32 ATIVO"
                stats_color = (0, 140, 255)

        # =====================================================================
        # MODO ESTEREO: GRID 2 LINHAS (CAM1/CAM2 | PAINEL CRISTA 1D + KALMAN)
        # =====================================================================

        else:

            # Grava apenas as entradas cruas das duas câmeras (antes de resize/retificação/HUD)
            if recorder.is_recording:
                recorder.submit(f0, f1, telemetry=telemetria_dados)

            try:
                data = scale_mgr.get()

                out_size = data["size"]
                geometry = data["geometry"]

                if (f0.shape[1], f0.shape[0]) != out_size:
                    f0 = cv2.resize(
                        f0,
                        out_size,
                        interpolation=cv2.INTER_AREA
                    )

                if (f1.shape[1], f1.shape[0]) != out_size:
                    f1 = cv2.resize(
                        f1,
                        out_size,
                        interpolation=cv2.INTER_AREA
                    )

                # Retificação.
                rect_l = cv2.remap(
                    f0,
                    geometry["map1x"],
                    geometry["map1y"],
                    cv2.INTER_LINEAR
                )

                rect_r = cv2.remap(
                    f1,
                    geometry["map2x"],
                    geometry["map2y"],
                    cv2.INTER_LINEAR
                )

                hough_vis_l = rect_l.copy()
                hough_vis_r = rect_r.copy()

                cx = out_size[0] // 2
                cy = out_size[1] // 2

                roi_radius = int(ROI_RADIUS_BASE * SCALES[scale_key])

                (
                    reconstruction,
                    roi_left,
                    roi_right,
                    edges_left,
                    edges_right
                ) = detectar_e_reconstruir(
                    rect_l,
                    rect_r,
                    geometry,
                    cx,
                    cy,
                    roi_radius,
                    SCALES[scale_key]
                )

                now_debug = time.time()
                if now_debug - t_debug_last >= 1.0:
                    t_debug_last = now_debug

                # -----------------------------------------------------------------
                # Resultado geométrico válido.
                # -----------------------------------------------------------------

                if reconstruction is not None:

                    angulo = reconstruction["bearing"]
                    dist_alvo = reconstruction["distance"]

                    historico_angulos.append(angulo)

                    media_angulo = int(
                        sum(historico_angulos)
                        / len(historico_angulos)
                    )

                    if dist_alvo >= 0:
                        stats_str = (
                            f"LINHA 3D | "
                            f"D MEDIA: {dist_alvo:.2f}m | "
                            f"Bearing: {angulo:+.1f} deg | "
                            f"Plano: {reconstruction['plane_sine']:.3f}"
                        )
                        stats_color = (0, 255, 0)
                    else:
                        stats_str = (
                            f"LINHA 2D (SEM PROFUNDIDADE) | "
                            f"Bearing: {angulo:+.1f} deg | "
                            f"Plano: {reconstruction['plane_sine']:.3f}"
                        )
                        stats_color = (0, 200, 255)

                    left_candidate = reconstruction["left"]
                    right_candidate = reconstruction["right"]

                    desenhar_segmento(
                        hough_vis_l,
                        left_candidate,
                        (0, 255, 0),
                        3
                    )

                    desenhar_segmento(
                        hough_vis_r,
                        right_candidate,
                        (0, 255, 0),
                        3
                    )

                    if visao_atualiza_angulo:
                        send_ang_serial(
                            media_angulo,
                            dist_alvo
                        )

                else:
                    stats_str = (
                        "SEM RECONSTRUCAO 3D VALIDA "
                        "| Verifique as duas deteccoes"
                    )

                # -----------------------------------------------------------------
                # ROI e rótulos de cada célula do grid
                # -----------------------------------------------------------------

                for frame in (hough_vis_l, hough_vis_r):
                    cv2.circle(
                        frame,
                        (cx, cy),
                        roi_radius,
                        (0, 255, 255),
                        1
                    )

                cv2.putText(
                    hough_vis_l,
                    "Cam1 (Esquerda)",
                    (10, out_size[1] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                cv2.putText(
                    hough_vis_r,
                    "Cam2 (Direita)",
                    (10, out_size[1] - 15),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                # -----------------------------------------------------------------
                # Montagem do Grid (2 linhas):
                # | Cam1 | Cam2 |
                # | Crista 1D + Hampel/Kalman |
                # -----------------------------------------------------------------
                row1_cams = cv2.hconcat([hough_vis_l, hough_vis_r])
                row2_sgbm = getattr(
                    detectar_e_reconstruir,
                    "last_sgbm_panel",
                    np.zeros((out_size[1], out_size[0] * 2, 3), dtype=np.uint8)
                )

                # Linhas divisórias do grid
                w_total = out_size[0] * 2
                h_cell = out_size[1]
                cv2.line(row1_cams, (out_size[0], 0), (out_size[0], h_cell), (90, 90, 90), 2)
                cv2.line(row2_sgbm, (0, 0), (w_total, 0), (90, 90, 90), 2)

                display = cv2.vconcat([
                    row1_cams,
                    row2_sgbm
                ])
            except Exception as exc:
                now_e = time.time()
                if now_e - t_err_last >= 2.0:
                    print(f"[AVISO VISAO ESTEREO] Erro no quadro (ignorado com seguranca): {exc}")
                    t_err_last = now_e
                display = _criar_frame_sem_camera(640, 360)
                stats_str = "ERRO TRANSITORIO NA VISAO ESTEREO | STM32 ATIVO"
                stats_color = (0, 140, 255)

        # =====================================================================
        # FPS E TRANSMISSÃO
        # =====================================================================

        now = time.time()

        if modo_atual == "SEM_CAMERAS":
            fps = 0.0
        else:
            fps = (
                0.9 * fps
                + 0.1 / max(now - t_last, 1e-6)
            )

        t_last = now

        draw_mini_hud(
            display,
            fps,
            stats_str,
            stats_color,
            visao_atualiza_angulo
        )

        # Indicador visual de gravação RAW apenas no display (nunca nos arquivos gravados)
        if recorder.is_recording and display.shape[1] >= 190:
            rec_st = recorder.get_status()
            dur_i = int(rec_st.get("duration_s", 0.0))
            rec_txt = f"REC RAW {dur_i // 60:02d}:{dur_i % 60:02d}"
            dw = display.shape[1]
            cv2.rectangle(display, (dw - 172, 8), (dw - 10, 36), (18, 18, 80), -1)
            cv2.rectangle(display, (dw - 172, 8), (dw - 10, 36), (40, 40, 235), 1)
            if int(now * 2) % 2 == 0:
                cv2.circle(display, (dw - 156, 22), 5, (30, 30, 255), -1)
            cv2.putText(
                display, rec_txt, (dw - 144, 27),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2
            )

        bridge.update_frame(display)

        # =====================================================================
        # GUI
        # =====================================================================

        k = -1

        if GUI_ENABLED:

            if (now - t_gui_last) >= gui_period:

                t_gui_last = now

                disp_local = display

                if GUI_SCALE != 1.0:
                    disp_local = cv2.resize(
                        display,
                        None,
                        fx=GUI_SCALE,
                        fy=GUI_SCALE,
                        interpolation=cv2.INTER_AREA
                    )

                try:
                    cv2.imshow(
                        "Stereo Reconstrucao 3D",
                        disp_local
                    )

                except Exception as e:
                    print(
                        f"[AVISO] Erro na GUI: {e}. "
                        "Desativando GUI local."
                    )

                    GUI_ENABLED = False

            if GUI_ENABLED:
                try:
                    k = cv2.waitKey(1) & 0xFF
                except Exception:
                    k = -1

        else:
            time.sleep(0.001)

        if k in (-1, 255):
            continue

        ch = chr(k) if k < 128 else ""

        # =====================================================================
        # TECLADO
        # =====================================================================

        if k in (ord("q"), 27):
            break

        elif ch in TECLAS_STM:
            send_cmd_serial(ch)

        elif ch == "v":
            visao_atualiza_angulo = not visao_atualiza_angulo

            status_txt = (
                "ATIVADO"
                if visao_atualiza_angulo
                else "PAUSADO"
            )

            print(
                ">> [VISAO] Envio automatico de angulo: "
                f"{status_txt}"
            )

        elif k in SCALES:

            scale_key = k

            if scale_mgr is not None:
                scale_mgr.set(SCALES[k])

            print(
                f">> [ESCALA] {SCALES[k] * 100:.0f}%"
            )

        elif ch == "!":
            resetar_stm32()

        elif ch == "r":
            st_rec = recorder.toggle()
            print(
                f">> [REC] {'GRAVANDO RAW' if st_rec['recording'] else 'PARADO'} "
                f"({st_rec.get('session', '-')})"
            )


if __name__ == "__main__":
    main()
