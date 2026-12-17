import cv2
import numpy as np
import os
import sys
import time
import threading
from collections import deque
import serial
import subprocess

# ===========================================================================
# FUNÇÃO DO STREAMER (FFMPEG COLETOR)
# ===========================================================================
def iniciar_streamer(width, height, scale):
    largura_atual = int(width * scale)
    altura_atual = int(height * scale)
    # ATENÇÃO: Como o script faz hconcat de TRÊS telas, multiplicamos a largura por 3
    largura_total_stream = largura_atual * 3
    
    command = [
        'ffmpeg',
        '-y',
        '-f', 'rawvideo',
        '-vcodec', 'rawvideo',
        '-pix_fmt', 'bgr24',
        '-s', f"{largura_total_stream}x{altura_atual}", 
        '-r', '20', 
        '-i', '-',
        '-c:v', 'libx264', # Pode trocar por 'h264_v4l2m2m' se quiser usar aceleração via hardware
        '-preset', 'ultrafast',
        '-tune', 'zerolatency',
        '-f', 'rtsp',
        'rtsp://localhost:8554/linha'
    ]
    return subprocess.Popen(command, stdin=subprocess.PIPE)


# ===========================================================================
# CLASSE DE CAPTURA ASSÍNCRONA
# ===========================================================================
class AsyncCamera:
    def __init__(self, src, name, width, height):
        self.src = src
        self.name = name
        self.width = width
        self.height = height

        self.frame = None
        self.last_frame_ts = 0.0
        self.lock = threading.Lock()

        self.running = False
        self._cap = None
        self._thread = None

        # Controle de reconexão em background (NUNCA reinicia o processo / STM32)
        self.reconnect_delay = 1.0
        self.max_reconnect_delay = 5.0
        self._failed_reconnects = 0

    def _open_camera(self, verbose=True):
        if verbose:
            print(f"[INFO] Conectando {self.name}...")

        # Dispositivo local (/dev/...) -> V4L2 direto. Sem backend explícito o
        # OpenCV tenta o GStreamer primeiro, que sempre falha aqui.
        is_local = isinstance(self.src, int) or str(self.src).startswith("/dev/")
        backend = cv2.CAP_V4L2 if is_local else cv2.CAP_ANY
        cap = cv2.VideoCapture(self.src, backend)

        if not cap.isOpened():
            cap.release()
            if verbose:
                print(f"[ERRO] Nao abriu {self.src}")
            return False

        if is_local:
            # MJPG antes da resolução: sem isso o driver escolhe YUYV sem
            # compressão (1280x720 @ 10 fps, ~18 MB/s por câmera), que satura
            # o USB 2.0 com duas câmeras e acaba travando o stream.
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        # Descarta alguns frames iniciais e garante que o stream entrega imagem
        got_frame = False
        for _ in range(5):
            ret, frame = cap.read()
            if not ret:
                break
            got_frame = True

        if not got_frame:
            cap.release()
            if verbose:
                print(f"[ERRO] {self.name} abriu mas nao entregou frames")
            return False

        self._cap = cap

        print(f"[OK] {self.name} conectada em background")
        return True

    def start(self):
        """Inicia a thread de captura/reconexão contínua.

        Mesmo que a câmera não esteja disponível no boot, a thread permanece
        ativa tentando reconectar em background (hot-plug) sem derrubar o app.
        """
        opened = self._open_camera()
        self.running = True
        self._thread = threading.Thread(
            target=self._loop,
            daemon=True,
            name=f"cam-{self.name}",
        )
        self._thread.start()
        return opened

    def _loop(self):
        while self.running:

            # ---------------------------------------------------------------
            # Verifica se temos uma captura válida
            # ---------------------------------------------------------------
            if self._cap is None or not self._cap.isOpened():

                if self._failed_reconnects == 0:
                    print(f"[AVISO] {self.name} desconectada. Tentando reconectar em background...")

                if self._cap is not None:
                    try:
                        self._cap.release()
                    except Exception:
                        pass
                    self._cap = None

                with self.lock:
                    self.frame = None

                backoff = min(
                    self.max_reconnect_delay,
                    self.reconnect_delay * (1.0 + 0.5 * min(self._failed_reconnects, 8))
                )
                time.sleep(backoff)

                if not self.running:
                    break

                verbose_try = (self._failed_reconnects < 2) or (self._failed_reconnects % 30 == 0)
                if self._open_camera(verbose=verbose_try):
                    self._failed_reconnects = 0
                    print(f"[OK] {self.name} reconectada!")
                else:
                    self._failed_reconnects += 1
                    if self._failed_reconnects in (3, 10) or (self._failed_reconnects % 30 == 0):
                        print(
                            f"[AVISO] {self.name} indisponivel apos {self._failed_reconnects} tentativas "
                            f"(controle/STM32/bridge seguem ativos; tentando a cada {self.max_reconnect_delay:.0f}s)."
                        )

                continue

            # ---------------------------------------------------------------
            # Tenta capturar frame
            # ---------------------------------------------------------------
            try:
                ret, frame = self._cap.read()
            except Exception:
                ret, frame = False, None

            if ret and frame is not None and frame.size > 0:

                frame = cv2.rotate(frame, cv2.ROTATE_180)
                with self.lock:
                    self.frame = frame
                    self.last_frame_ts = time.monotonic()
                self._failed_reconnects = 0

            else:

                # -----------------------------------------------------------
                # A câmera provavelmente caiu.
                # Libera o VideoCapture para que uma nova instância possa
                # ser criada quando o dispositivo USB voltar, SEM derrubar o app.
                # -----------------------------------------------------------
                print(f"[AVISO] Falha ao ler {self.name}. Liberando captura e reconectando...")

                try:
                    self._cap.release()
                except Exception:
                    pass
                self._cap = None

                with self.lock:
                    self.frame = None

                time.sleep(self.reconnect_delay)

    def read(self, max_age_s: float = 2.0):
        with self.lock:
            if self.frame is None:
                return None
            if max_age_s > 0 and (time.monotonic() - self.last_frame_ts) > max_age_s:
                return None
            return self.frame.copy()

    def stop(self):
        self.running = False

        if self._thread is not None:
            self._thread.join(timeout=1.0)

        if self._cap is not None:
            self._cap.release()
            self._cap = None

        with self.lock:
            self.frame = None
