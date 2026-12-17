import json
import math
import os
import shutil
import threading
import time
from datetime import datetime, timezone
from typing import Callable, Dict, List, Optional, Tuple, Union

# Caminho padrão: mpu_calib.json em Raspberry/ (separado de ../calib.json dos motores do wizard!)
DEFAULT_CALIB_PATH = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "mpu_calib.json")
)

# Versão do schema — incremente se mudar a ordem ou quantidade de campos
SCHEMA_VERSION = 1

# IMPORTANTE: mantenha exatamente a mesma ordem e quantidade de campos do STM32
CALIB_FIELDS: Tuple[str, ...] = (
    "gyro_bias_x",
    "gyro_bias_y",
    "gyro_bias_z",
    "theta_offset_x",
    "theta_offset_y",
)


def compute_xor_checksum(body: str) -> str:
    """Calcula checksum XOR de 8 bits (2 dígitos hex maiúsculos) sobre o corpo ASCII."""
    cs = 0
    for byte in body.encode("ascii"):
        cs ^= byte
    return f"{cs:02X}"


def verify_and_strip_frame(line: str) -> Optional[str]:
    """
    Valida o formato '<CORPO>*<XX>' e retorna '<CORPO>' se o checksum bater.
    Retorna None se o frame estiver corrompido ou sem checksum.
    """
    line = line.strip()
    if "*" not in line:
        return None
    body, rx_cs = line.rsplit("*", 1)
    if len(rx_cs) != 2:
        return None
    try:
        expected = compute_xor_checksum(body)
    except UnicodeEncodeError:
        return None
    return body if rx_cs.upper() == expected else None


class CalibrationManager:
    """
    Gerencia persistência e sincronização de calibração STM32 <-> Raspberry Pi.

    Protocolo serial (terminado em '\\n', com checksum XOR '*XX'):
      - STM32 -> RPi (ao concluir calibração): CAL_SAVE:v1,v2,v3,v4*XX
      - STM32 -> RPi (no boot se descalibrado): CAL_REQ
      - RPi -> STM32 (no boot ou após CAL_REQ): CAL_LOAD:v1,v2,v3,v4*XX
      - STM32 -> RPi (confirmação de carga):    CAL_ACK:OK | CAL_ACK:ERR_<MOTIVO>
    """

    def __init__(
        self,
        filepath: str = DEFAULT_CALIB_PATH,
        fields: Tuple[str, ...] = CALIB_FIELDS,
    ):
        self.filepath = os.path.abspath(filepath)
        self.backup_path = f"{self.filepath}.bak"
        self.fields = fields

        self._io_lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._ack_event = threading.Event()
        self._last_ack: Optional[str] = None

        self._write_fn: Optional[Callable[[Union[str, bytes]], None]] = None
        self._encode_bytes: bool = True

    def bind_serial(
        self,
        write_fn: Callable[[Union[str, bytes]], None],
        encode_bytes: bool = True,
    ) -> None:
        """Registra a função de escrita serial para permitir reenvio automático em CAL_REQ."""
        self._write_fn = write_fn
        self._encode_bytes = encode_bytes

    def _validate_params(self, params: Dict[str, float]) -> Optional[List[float]]:
        """Valida presença de todos os campos e garante números finitos (sem NaN/Inf)."""
        ordered: List[float] = []
        for name in self.fields:
            if name not in params:
                return None
            try:
                val = float(params[name])
            except (TypeError, ValueError):
                return None
            if not math.isfinite(val):
                return None
            ordered.append(val)
        return ordered

    def _read_json_file(self, path: str) -> Optional[Dict[str, float]]:
        if not os.path.exists(path):
            return None
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if not isinstance(data, dict):
                return None
            if data.get("schema_version") != SCHEMA_VERSION:
                return None
            if not data.get("calibrated"):
                return None
            params = data.get("params")
            if not isinstance(params, dict):
                return None
            if self._validate_params(params) is None:
                return None
            return {k: float(params[k]) for k in self.fields}
        except (OSError, json.JSONDecodeError, ValueError):
            return None

    def load_params(self) -> Optional[Dict[str, float]]:
        """Carrega calib.json; se estiver corrompido, tenta fallback automático em calib.json.bak."""
        with self._io_lock:
            params = self._read_json_file(self.filepath)
            if params is not None:
                return params

            backup_params = self._read_json_file(self.backup_path)
            if backup_params is not None:
                print(f"[CALIB] {os.path.basename(self.filepath)} inválido; recuperado via backup.")
                return backup_params

            return None

    def save_params(self, values: List[float]) -> bool:
        """Persiste os parâmetros em JSON de forma atômica (tmp + fsync + backup + replace)."""
        if len(values) != len(self.fields):
            print(
                f"[CALIB] Quantidade incompatível: recebidos {len(values)}, "
                f"esperados {len(self.fields)}."
            )
            return False

        if not all(math.isfinite(v) for v in values):
            print("[CALIB] Valores não-finitos (NaN/Inf) rejeitados.")
            return False

        payload = {
            "schema_version": SCHEMA_VERSION,
            "calibrated": True,
            "updated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "params": {name: val for name, val in zip(self.fields, values)},
        }

        with self._io_lock:
            try:
                os.makedirs(os.path.dirname(self.filepath), exist_ok=True)

                # Preserva última calibração válida como backup antes de sobrescrever
                if os.path.exists(self.filepath) and self._read_json_file(self.filepath):
                    shutil.copy2(self.filepath, self.backup_path)

                tmp_path = f"{self.filepath}.tmp"
                with open(tmp_path, "w", encoding="utf-8") as f:
                    json.dump(payload, f, indent=2)
                    f.flush()
                    os.fsync(f.fileno())

                os.replace(tmp_path, self.filepath)
                print(f"[CALIB] Salvo com sucesso em {self.filepath}: {payload['params']}")
                return True
            except OSError as e:
                print(f"[CALIB] Erro de I/O ao salvar calibração: {e}")
                return False

    def _build_load_frame(self, params: Dict[str, float]) -> str:
        ordered = [params[name] for name in self.fields]
        values_csv = ",".join(f"{v:.6f}" for v in ordered)
        body = f"CAL_LOAD:{values_csv}"
        cs = compute_xor_checksum(body)
        return f"{body}*{cs}\n"

    def send_to_stm(
        self,
        write_fn: Optional[Callable[[Union[str, bytes]], None]] = None,
        encode_bytes: Optional[bool] = None,
        boot_delay: float = 0.0,
        ack_timeout: float = 1.5,
        retries: int = 4,
    ) -> bool:
        """
        Envia CAL_LOAD para o STM32 e aguarda CAL_ACK:OK com retries.
        Thread-safe: evita envios concorrentes se CAL_REQ chegar durante o boot.
        """
        writer = write_fn or self._write_fn
        use_bytes = self._encode_bytes if encode_bytes is None else encode_bytes

        if writer is None:
            print("[CALIB] Função de escrita serial não configurada.")
            return False

        params = self.load_params()
        if params is None:
            print(f"[CALIB] Nenhum {os.path.basename(self.filepath)} válido encontrado em {self.filepath}. Aguardando calibração ('z').")
            return False

        frame = self._build_load_frame(params)
        wire_data: Union[str, bytes] = frame.encode("ascii") if use_bytes else frame

        with self._send_lock:
            if boot_delay > 0:
                time.sleep(boot_delay)

            for attempt in range(1, retries + 1):
                self._ack_event.clear()
                self._last_ack = None

                try:
                    writer(wire_data)
                    print(f"[CALIB] Envio {attempt}/{retries}: {frame.strip()}")
                except Exception as e:
                    print(f"[CALIB] Falha na escrita serial: {e}")
                    time.sleep(0.5)
                    continue

                if self._ack_event.wait(timeout=ack_timeout):
                    if self._last_ack == "OK":
                        print("[CALIB] STM32 confirmou calibração (CAL_ACK:OK).")
                        return True
                    print(f"[CALIB] STM32 rejeitou calibração: {self._last_ack}")
                    return False

            print("[CALIB] Timeout aguardando CAL_ACK:OK do STM32.")
            return False

    def start_sync_thread(
        self,
        write_fn: Callable[[Union[str, bytes]], None],
        encode_bytes: bool = True,
        boot_delay: float = 1.2,
        ack_timeout: float = 1.5,
        retries: int = 4,
    ) -> threading.Thread:
        """Registra a serial e dispara a sincronização inicial sem bloquear o boot."""
        self.bind_serial(write_fn, encode_bytes=encode_bytes)
        t = threading.Thread(
            target=self.send_to_stm,
            kwargs={
                "boot_delay": boot_delay,
                "ack_timeout": ack_timeout,
                "retries": retries,
            },
            name="CalibSyncThread",
            daemon=True,
        )
        t.start()
        return t

    def handle_serial_line(self, line: str) -> bool:
        """
        Intercepta mensagens do protocolo de calibração na thread de leitura serial.
        Retorna True se a linha foi consumida (não deve seguir para o parser de telemetria).
        """
        clean = line.strip()
        if not clean:
            return False

        if clean.startswith("CAL_SAVE:"):
            body = verify_and_strip_frame(clean)
            if body is None:
                print(f"[CALIB] Checksum inválido em CAL_SAVE ignorado: '{clean}'")
                return True

            raw_csv = body.split(":", 1)[1].strip()
            try:
                values = [float(x.strip()) for x in raw_csv.split(",") if x.strip()]
            except ValueError as e:
                print(f"[CALIB] Erro de parse em CAL_SAVE: {e}")
                return True

            self.save_params(values)
            return True

        if clean.startswith("CAL_ACK:"):
            self._last_ack = clean.split(":", 1)[1].strip()
            self._ack_event.set()
            return True

        if clean == "CAL_REQ":
            print("[CALIB] STM32 solicitou calibração (CAL_REQ).")
            if self._write_fn is not None and self.load_params() is not None:
                threading.Thread(
                    target=self.send_to_stm,
                    kwargs={"boot_delay": 0.0, "ack_timeout": 1.5, "retries": 2},
                    name="CalibReqResponder",
                    daemon=True,
                ).start()
            return True

        return False

    def invalidate(self) -> bool:
        """Remove calib.json e backup para forçar nova calibração no próximo boot."""
        with self._io_lock:
            ok = True
            for path in (self.filepath, self.backup_path):
                if os.path.exists(path):
                    try:
                        os.remove(path)
                    except OSError as e:
                        print(f"[CALIB] Erro ao remover {path}: {e}")
                        ok = False
            return ok