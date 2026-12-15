"""STM32F4 Virtual fiel ao firmware/main.cpp consolidado.

Implementa em tempo real (200 Hz física + 25 Hz telemetria TEL v3 de 27 campos):
  - Malha de anti-balanço XY ('p') com zona morta de prumo (0,35° / 1,0 °/s)
  - 3 modos de Heading:
      * H0: OFF
      * H1: VISÃO (acompanha V<bearing> <D> por evento com compensação de latência)
      * H2: MANUAL (ignora visão no setpoint; acumula incrementos ±5/±10/±15 e aceita HA<deg>)
      * Flag 16384 (FLAG_YAW_MANUAL) na telemetria
  - Polia BTS7960 ('a'/'d'/'c') com watchdog real em tempo de parede (default 600 ms,
    ajustável ao vivo para comparar 250 ms vs 600 ms) + encoder AS5600 (140 voltas)
  - Pinça BTS7960 ('w'/'s'/'x') com fins de curso PB14/PB15 (flags 4096 / 8192)
  - Servo de corte de emergência ('F', PB3 180° por 1000 ms não bloqueante)
  - Bateria 3S LiPo (tensão + corrente sob carga + calibração B<V>)
  - Calibração MPU ('z'/'Z'), parada geral ('k'), ganhos G0..G10 / R, cabo L<m>
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from typing import Callable, Optional


def wrap180(deg: float) -> float:
    return ((deg + 180.0) % 360.0) - 180.0


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


GAIN_NAMES = (
    "vel_kp", "vel_ki", "vel_kd",
    "yaw_kp", "yaw_ki", "yaw_kd", "yaw_tz_max", "yaw_int_max",
    "vel_mode", "d_pino_cg", "k_bamb",
)
GAIN_MIN = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
GAIN_MAX = (80.0, 20.0, 20.0, 60.0, 20.0, 40.0, 20.0, 5.0, 2.0, 1.0, 40.0)


class VirtualSTM32:
    """Emulador de alta fidelidade do STM32F4 Black Pill rodando firmware/main.cpp."""

    def __init__(self, on_tx_line: Optional[Callable[[str], None]] = None):
        self.on_tx_line = on_tx_line
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Parâmetros físicos (idênticos ao firmware/main.cpp)
        self.mass_kg = 12.0
        self.r_p = 0.70
        self.iz = 1.728
        self.g_acc = 9.80665
        self.L_m = 5.0

        # Curva dos 3 motores (a=0°, b=+120°, c=-120° invertido CW)
        self.f_max_500 = 18.0
        self.rev_ratio = 0.60
        self.db_us = 30.0
        self.pwm_limit_us = 450
        self.esc_latch_us = 60.0
        self.kf_fwd = self.f_max_500 / ((500.0 - self.db_us) ** 2)
        self.kf_rev = self.kf_fwd * self.rev_ratio
        self.motor_geom = [
            (1.0, 0.0, +1.0),
            (-0.5, 0.8660254, +1.0),
            (0.5, 0.8660254, -1.0),
        ]

        # Ganhos G0..G10 (mesmos defaults do firmware/main.cpp)
        self.gains = [
            18.0, 0.0, 0.0,      # vel_kp, vel_ki, vel_kd
            10.0, 0.0, 7.0,      # yaw_kp, yaw_ki, yaw_kd
            8.0, 0.5,            # yaw_tz_max, yaw_int_max
            2.0, 0.15, 6.0,      # vel_mode, d_pino_cg, k_bamb
        ]

        self._boot_t = time.monotonic()
        self.cmd_log: deque = deque(maxlen=80)
        self.reset_all()

    def reset_all(self) -> None:
        """Reinicia o estado físico e das malhas (pronto para ensaio)."""
        with self._lock:
            self._boot_t = time.monotonic()
            # Estado físico no mundo (pequena inclinação inicial para ficar vivo)
            self.theta_x = math.radians(4.0)
            self.theta_y = math.radians(-2.5)
            self.omega_x = 0.0
            self.omega_y = 0.0
            self.yaw_deg = 0.0
            self.rate_z_dps = 0.0

            # Perturbações externas (injetáveis pelo painel)
            self.ext_fx = 0.0
            self.ext_fy = 0.0
            self.ext_tz = 0.0
            self.ext_until_s = 0.0

            # Malhas (calibração já válida no simulador para facilitar testes manuais)
            self.calib_ok = True
            self.mpu_falhou = False
            self.yaw_ativo = False
            self.yaw_manual = False
            self.anti_balanco_ativo = False
            self.repouso_prumo_ativo = False
            self.yaw_em_repouso = False

            self.desired_yaw = 0.0
            self.integral_yaw = 0.0
            self.last_err_yaw = 0.0
            self.F_cmd_x = 0.0
            self.F_cmd_y = 0.0
            self.tz_cmd = 0.0
            self.vhat_x = 0.0
            self.vhat_y = 0.0
            self.esc_us = [1500, 1500, 1500]

            # Visão (V<bearing> <D>)
            self.vision_bearing = 0.0
            self.vision_D = -1.0
            self.vision_idade_s = 0.10
            self.vision_last_s = 0.0
            self.vision_novo = False

            # Polia + Watchdog real em wall-clock + Encoder AS5600
            self.watchdog_timeout_ms = 600.0
            self.polia_em_movimento = False
            self.polia_sentido = 0  # -1 abrindo, +1 fechando, 0 parado
            self.ultimo_comando_polia_s = 0.0
            self.watchdog_trips = 0
            self.polia_rx_count = 0
            self.polia_last_dt_ms = 0.0

            self.enc_ok = 1
            self.enc_voltas = 0.0
            self.enc_voltas_max = 140.0
            self.enc_pct = 0.0
            self.enc_estado = 0

            # Pinça (0.0 = base/travada PB15, 1.0 = topo/aberta PB14)
            self.pinca_pos = 0.0
            self.pinca_motor = 0
            self.bateu_cima = False
            self.bateu_baixo = True

            # Servo de corte de emergência (PB3)
            self.corte_ativo = False
            self.corte_fim_s = 0.0

            # Bateria 3S LiPo
            self.v_batt_base = 12.38
            self.v_batt = 12.38
            self.i_batt = 0.45

            self._log("SYS", "STM32 Virtual reiniciado (calib_ok=1, watchdog=600 ms)")

    def _log(self, tag: str, msg: str) -> None:
        t = time.monotonic() - self._boot_t
        self.cmd_log.append({
            "t": round(t, 2),
            "tag": tag,
            "msg": msg,
        })

    def _emit_line(self, line: str, log_tx: bool = False) -> None:
        if log_tx:
            self._log("TX", line)
        if self.on_tx_line is not None:
            try:
                self.on_tx_line(line)
            except Exception:
                pass

    # -------------------------------------------------------------- lifecycle

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True, name="sim-stm32")
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None

    def _run_loop(self) -> None:
        dt_ctrl = 0.005     # 200 Hz
        dt_tel = 0.040      # 25 Hz
        next_ctrl = time.monotonic()
        next_tel = next_ctrl + dt_tel
        while self._running:
            now = time.monotonic()
            if now >= next_ctrl:
                self._step_200hz(dt_ctrl, now)
                next_ctrl += dt_ctrl
                if now - next_ctrl > 0.05:
                    next_ctrl = now + dt_ctrl
            if now >= next_tel:
                line = self._build_telemetry_line(now)
                self._emit_line(line, log_tx=False)
                next_tel += dt_tel
                if now - next_tel > 0.2:
                    next_tel = now + dt_tel
            time.sleep(0.001)

    # ------------------------------------------------------------ controle + física

    def _vision_fresh_unlocked(self, now: float) -> bool:
        return self.vision_last_s > 0.0 and (now - self.vision_last_s) < 0.5

    def _parada_geral_unlocked(self, msg: str) -> None:
        self.yaw_ativo = False
        self.yaw_manual = False
        self.anti_balanco_ativo = False
        self.repouso_prumo_ativo = False
        self.yaw_em_repouso = False
        self.integral_yaw = 0.0
        self.F_cmd_x = 0.0
        self.F_cmd_y = 0.0
        self.tz_cmd = 0.0
        self.esc_us = [1500, 1500, 1500]
        self.polia_em_movimento = False
        self.polia_sentido = 0
        self.enc_estado = 0
        self.pinca_motor = 0
        self._emit_line(msg, log_tx=True)

    def _force_to_pwm_us(self, f: float) -> int:
        if abs(f) < 0.01:
            return 1500
        if f > 0.0:
            u = self.db_us + math.sqrt(f / self.kf_fwd)
        else:
            u = -(self.db_us + math.sqrt(-f / self.kf_rev))
        if abs(u) < self.esc_latch_us:
            return 1500
        u = clamp(u, -self.pwm_limit_us, self.pwm_limit_us)
        return int(round(1500.0 + u))

    def _pwm_us_to_force(self, pwm: int) -> float:
        u = pwm - 1500.0
        if abs(u) <= self.db_us:
            return 0.0
        if u > 0.0:
            return self.kf_fwd * ((u - self.db_us) ** 2)
        return -self.kf_rev * ((-u - self.db_us) ** 2)

    def _step_200hz(self, dt: float, now: float) -> None:
        with self._lock:
            # 1. Watchdog da polia (wall-clock real!)
            if self.polia_em_movimento:
                age_ms = (now - self.ultimo_comando_polia_s) * 1000.0
                if age_ms > self.watchdog_timeout_ms:
                    self.polia_em_movimento = False
                    self.polia_sentido = 0
                    self.enc_estado = 0
                    self.watchdog_trips += 1
                    self._emit_line(
                        f">> POLIA: WATCHDOG ({age_ms:.0f} ms > {self.watchdog_timeout_ms:.0f} ms) -> Motor PARADO",
                        log_tx=True,
                    )

            # 2. Encoder AS5600 (simula 12 voltas/s girando)
            if self.polia_em_movimento and self.polia_sentido != 0:
                self.enc_voltas += self.polia_sentido * 12.0 * dt
                self.enc_estado = self.polia_sentido
                self.enc_pct = clamp((abs(self.enc_voltas) / max(self.enc_voltas_max, 0.1)) * 100.0, 0.0, 100.0)
            else:
                self.enc_estado = 0

            # 3. Pinça com fins de curso PB14 / PB15 (~1.5 s curso completo)
            if self.pinca_motor != 0:
                self.pinca_pos = clamp(self.pinca_pos + self.pinca_motor * 0.65 * dt, 0.0, 1.0)
                self.bateu_cima = self.pinca_pos >= 0.999
                self.bateu_baixo = self.pinca_pos <= 0.001
                if self.bateu_cima and self.pinca_motor == 1:
                    self.pinca_motor = 0
                    self._emit_line("[PARADA] Atingiu o topo! So pode descer ('s').", log_tx=True)
                elif self.bateu_baixo and self.pinca_motor == -1:
                    self.pinca_motor = 0
                    self._emit_line("[PARADA] Atingiu a base! So pode subir ('w').", log_tx=True)

            # 4. Retorno automático do servo de corte (PB3, 1 s)
            if self.corte_ativo and now >= self.corte_fim_s:
                self.corte_ativo = False
                self._emit_line(">> [CORTE]: Servo PB3 retornou a 0 deg.", log_tx=True)

            # 5. Rotação mundo -> corpo para leituras do corpo
            psi = math.radians(self.yaw_deg)
            cpsi, spsi = math.cos(psi), math.sin(psi)
            sx_body = cpsi * self.theta_x + spsi * self.theta_y
            sy_body = -spsi * self.theta_x + cpsi * self.theta_y
            wx_body = cpsi * self.omega_x + spsi * self.omega_y
            wy_body = -spsi * self.omega_x + cpsi * self.omega_y

            self.vhat_x = self.L_m * wx_body
            self.vhat_y = self.L_m * wy_body

            # 6. Anti-balanço XY ('p')
            if self.anti_balanco_ativo and self.calib_ok and not self.mpu_falhou:
                tilt_deg = math.degrees(math.hypot(sx_body, sy_body))
                w_dps = math.degrees(math.hypot(wx_body, wy_body))
                if not self.repouso_prumo_ativo:
                    if tilt_deg < 0.35 and w_dps < 1.0:
                        self.repouso_prumo_ativo = True
                else:
                    if tilt_deg > 0.55 or w_dps > 1.5:
                        self.repouso_prumo_ativo = False
                if self.repouso_prumo_ativo:
                    self.F_cmd_x = 0.0
                    self.F_cmd_y = 0.0
                else:
                    kp_v = self.gains[0]
                    self.F_cmd_x = clamp(-kp_v * self.vhat_x, -15.5, 15.5)
                    self.F_cmd_y = clamp(-kp_v * self.vhat_y, -15.5, 15.5)
            else:
                self.F_cmd_x = 0.0
                self.F_cmd_y = 0.0
                self.repouso_prumo_ativo = False

            # 7. Controle de Heading (H0 / H1 Visão / H2 Manual)
            if self.vision_novo:
                self.vision_novo = False
                if not self.yaw_manual:
                    yaw_no_quadro = self.yaw_deg - self.rate_z_dps * self.vision_idade_s
                    self.desired_yaw = wrap180(yaw_no_quadro + self.vision_bearing)

            err_deg = wrap180(self.desired_yaw - self.yaw_deg)
            if self.yaw_ativo and self.calib_ok and not self.mpu_falhou:
                if not self.yaw_em_repouso:
                    if abs(err_deg) < 1.0 and abs(self.rate_z_dps) < 2.0:
                        self.yaw_em_repouso = True
                else:
                    if abs(err_deg) > 1.5 or abs(self.rate_z_dps) > 4.0:
                        self.yaw_em_repouso = False

                if self.yaw_em_repouso:
                    self.tz_cmd = 0.0
                    self.integral_yaw = 0.0
                else:
                    if (err_deg * self.last_err_yaw) < 0.0:
                        self.integral_yaw = 0.0
                    err_rad = math.radians(err_deg)
                    rz_rad = math.radians(self.rate_z_dps)
                    kp_y, ki_y, kd_y, tz_max, int_max = self.gains[3:8]
                    self.integral_yaw = clamp(self.integral_yaw + err_rad * dt, -int_max, int_max)
                    tz = kp_y * err_rad + ki_y * self.integral_yaw - kd_y * rz_rad
                    self.tz_cmd = clamp(tz, -tz_max, tz_max)
            else:
                self.tz_cmd = 0.0
                self.integral_yaw = 0.0
                self.yaw_em_repouso = False
            self.last_err_yaw = err_deg

            # 8. Alocação conjunta Força + Torque (SC-03) -> PWM dos 3 ESCs
            f_yaw = self.tz_cmd / (3.0 * self.r_p)
            fx_req = self.F_cmd_x
            fy_req = self.F_cmd_y
            # Pseudo-inversa para os 3 vetores tangenciais a 120° (A=0°, B=+120°, C=-120° inv.)
            f_rot = [
                (2.0 / 3.0) * fx_req + f_yaw,
                (-1.0 / 3.0) * fx_req + (1.0 / math.sqrt(3.0)) * fy_req + f_yaw,
                (-1.0 / 3.0) * fx_req - (1.0 / math.sqrt(3.0)) * fy_req + f_yaw,
            ]
            # Motor C é invertido (yaw_sign = -1)
            f_cmd_motor = [f_rot[0], f_rot[1], -f_rot[2]]
            self.esc_us = [self._force_to_pwm_us(f) for f in f_cmd_motor]

            # Força e torque reais produzidos pelos ESCs
            f_real = [self._pwm_us_to_force(p) for p in self.esc_us]
            fx_body_real = sum(f_real[i] * self.motor_geom[i][0] for i in range(3))
            fy_body_real = sum(f_real[i] * self.motor_geom[i][1] for i in range(3))
            tz_real = sum(f_real[i] * self.motor_geom[i][2] * self.r_p for i in range(3))

            # Rotação corpo -> mundo
            fx_world = cpsi * fx_body_real - spsi * fy_body_real
            fy_world = spsi * fx_body_real + cpsi * fy_body_real

            # Perturbações externas temporárias
            if now > self.ext_until_s:
                self.ext_fx = 0.0
                self.ext_fy = 0.0
                self.ext_tz = 0.0

            # 9. Integração da dinâmica (pêndulo esférico + rotação em Z com arrasto suave)
            alpha_x = -(self.g_acc / self.L_m) * math.sin(self.theta_x) + (fx_world + self.ext_fx) / (self.mass_kg * self.L_m) - 0.04 * self.omega_x
            alpha_y = -(self.g_acc / self.L_m) * math.sin(self.theta_y) + (fy_world + self.ext_fy) / (self.mass_kg * self.L_m) - 0.04 * self.omega_y
            self.omega_x += alpha_x * dt
            self.omega_y += alpha_y * dt
            self.theta_x = clamp(self.theta_x + self.omega_x * dt, -0.75, 0.75)
            self.theta_y = clamp(self.theta_y + self.omega_y * dt, -0.75, 0.75)

            alpha_z_rad = (tz_real + self.ext_tz - 0.25 * math.radians(self.rate_z_dps)) / self.iz
            self.rate_z_dps += math.degrees(alpha_z_rad) * dt
            self.yaw_deg = wrap180(self.yaw_deg + self.rate_z_dps * dt)

            # 10. Bateria 3S realista
            thruster_load = sum(abs(f) for f in f_real) * 0.55
            mech_load = (2.2 if self.polia_em_movimento else 0.0) + (1.4 if self.pinca_motor != 0 else 0.0)
            self.i_batt = 0.45 + thruster_load + mech_load
            self.v_batt = clamp(self.v_batt_base - self.i_batt * 0.035, 9.5, 13.0)

    # ------------------------------------------------------------ telemetria

    def _build_telemetry_line(self, now: float) -> str:
        with self._lock:
            psi = math.radians(self.yaw_deg)
            cpsi, spsi = math.cos(psi), math.sin(psi)
            sx_deg = math.degrees(cpsi * self.theta_x + spsi * self.theta_y)
            sy_deg = math.degrees(-spsi * self.theta_x + cpsi * self.theta_y)
            wx_dps = math.degrees(cpsi * self.omega_x + spsi * self.omega_y)
            wy_dps = math.degrees(-spsi * self.omega_x + cpsi * self.omega_y)

            v_fresh = self._vision_fresh_unlocked(now)
            flags = (
                (1 if self.yaw_ativo else 0)
                | (2 if self.anti_balanco_ativo else 0)
                | (4 if self.calib_ok else 0)
                | (8 if v_fresh else 0)
                | (32 if self.mpu_falhou else 0)
                | (64 if self.repouso_prumo_ativo else 0)
                | (128 if self.yaw_em_repouso else 0)
                | (256 if 0.5 <= self.gains[8] < 1.5 else 0)
                | (512 if self.gains[8] >= 1.5 else 0)
                | (1024 if self.pinca_motor == 1 else 0)
                | (2048 if self.pinca_motor == -1 else 0)
                | (4096 if self.bateu_cima else 0)
                | (8192 if self.bateu_baixo else 0)
                | (16384 if self.yaw_manual else 0)
            )
            t_ms = int((now - self._boot_t) * 1000)
            b_out = self.vision_bearing if v_fresh else 0.0
            d_out = self.vision_D if v_fresh else -1.0

            return (
                f"TEL,{t_ms},{self.yaw_deg:.2f},{b_out:.2f},{self.desired_yaw:.2f},{self.rate_z_dps:.2f},"
                f"{sx_deg:.3f},{sy_deg:.3f},{wx_dps:.3f},{wy_dps:.3f},"
                f"{self.esc_us[0]},{self.esc_us[1]},{self.esc_us[2]},"
                f"{self.L_m:.2f},{d_out:.2f},{flags},"
                f"{self.F_cmd_x:.2f},{self.F_cmd_y:.2f},{self.tz_cmd:.2f},"
                f"{self.vhat_x:.3f},{self.vhat_y:.3f},"
                f"{self.enc_ok},{self.enc_voltas:.2f},{self.enc_pct:.1f},{self.enc_estado},"
                f"{self.v_batt:.2f},{self.i_batt:.2f}"
            )

    # ------------------------------------------------------------ comandos

    def handle_command(self, raw_cmd: str, source: str = "UI") -> None:
        cmd = raw_cmd.strip()
        if not cmd:
            return
        now = time.monotonic()

        with self._lock:
            is_vision = cmd.startswith("V") and len(cmd) > 1
            is_polia_keepalive = (
                cmd in ("a", "d")
                and self.polia_em_movimento
                and ((cmd == "a" and self.polia_sentido == -1) or (cmd == "d" and self.polia_sentido == 1))
            )
            if not is_vision and not is_polia_keepalive:
                self._log(f"RX:{source}", cmd)

            # 1. Visão V<bearing> <D> [idade_ms]
            if is_vision:
                parts = cmd[1:].split()
                if len(parts) >= 2:
                    try:
                        b = float(parts[0])
                        d = float(parts[1])
                        idade = float(parts[2]) * 0.001 if len(parts) >= 3 else 0.10
                        if abs(b) <= 180.0:
                            self.vision_bearing = b
                            self.vision_D = d
                            self.vision_idade_s = clamp(idade, 0.0, 0.99)
                            self.vision_last_s = now
                            self.vision_novo = True
                    except ValueError:
                        pass
                return

            # 2. Modos explícitos de Heading: H0 / H1 / H2 / HA<graus>
            if cmd[0] == "H" and len(cmd) >= 2:
                if cmd[1] == "0":
                    self.yaw_ativo = False
                    self.yaw_manual = False
                    self.integral_yaw = 0.0
                    self.tz_cmd = 0.0
                    self.yaw_em_repouso = False
                    self._emit_line(">> [YAW]: DESATIVADO (H0)", log_tx=True)
                    return
                if cmd[1] in ("1", "2"):
                    if not self.calib_ok or self.mpu_falhou:
                        self._emit_line("[RECUSADO] Yaw: MPU sem calibracao valida ou em falha.", log_tx=True)
                        return
                    novo_manual = (cmd[1] == "2")
                    mudou = (not self.yaw_ativo) or (self.yaw_manual != novo_manual)
                    self.yaw_ativo = True
                    self.yaw_manual = novo_manual
                    if mudou:
                        self.desired_yaw = self.yaw_deg
                        self.integral_yaw = 0.0
                        self.yaw_em_repouso = False
                    if self.yaw_manual:
                        self.vision_novo = False
                    self._emit_line(
                        ">> [YAW]: MODO MANUAL ATIVADO (H2 — visao ignorada no setpoint)"
                        if self.yaw_manual else
                        ">> [YAW]: MODO VISAO ATIVADO (H1 — seguindo angulo da camera)",
                        log_tx=True,
                    )
                    return
                if cmd[1] == "A" and len(cmd) > 2:
                    try:
                        ang = float(cmd[2:])
                        if abs(ang) <= 360.0:
                            self.desired_yaw = wrap180(ang)
                            self.integral_yaw = 0.0
                            self.yaw_em_repouso = False
                            self._emit_line(f">> [YAW MANUAL] setpoint = {self.desired_yaw:.2f}", log_tx=True)
                    except ValueError:
                        pass
                    return

            # 3. Comandos de 1 caractere
            if len(cmd) == 1:
                c = cmd[0]
                if c in ("k", "K"):
                    self._parada_geral_unlocked(">> [STM]: PARADA GERAL (loops off + ESCs neutro + mecanismos)")
                    return
                if c in ("f", "F"):
                    self.corte_ativo = True
                    self.corte_fim_s = now + 1.0
                    self._emit_line(">> [CORTE]: Servo PB3 acionado em 180 deg por 1000 ms!", log_tx=True)
                    return
                if c == "a":
                    mudou = (not self.polia_em_movimento) or (self.polia_sentido != -1)
                    if self.ultimo_comando_polia_s > 0 and self.polia_em_movimento:
                        self.polia_last_dt_ms = (now - self.ultimo_comando_polia_s) * 1000.0
                    self.ultimo_comando_polia_s = now
                    self.polia_em_movimento = True
                    self.polia_sentido = -1
                    self.polia_rx_count += 1
                    if mudou:
                        self._emit_line(">> POLIA: ABRINDO (Sentido A)", log_tx=True)
                    return
                if c == "d":
                    mudou = (not self.polia_em_movimento) or (self.polia_sentido != 1)
                    if self.ultimo_comando_polia_s > 0 and self.polia_em_movimento:
                        self.polia_last_dt_ms = (now - self.ultimo_comando_polia_s) * 1000.0
                    self.ultimo_comando_polia_s = now
                    self.polia_em_movimento = True
                    self.polia_sentido = 1
                    self.polia_rx_count += 1
                    if mudou:
                        self._emit_line(">> POLIA: FECHANDO (Sentido D)", log_tx=True)
                    return
                if c == "c":
                    self.polia_em_movimento = False
                    self.polia_sentido = 0
                    self.enc_estado = 0
                    self._emit_line(">> POLIA: Motor PARADO", log_tx=True)
                    return
                if c == "w":
                    if not self.bateu_cima:
                        self.pinca_motor = 1
                        self._emit_line(">> PINCA: SUBINDO / ABRINDO", log_tx=True)
                    else:
                        self._emit_line("[BLOQUEADO] Topo atingido!", log_tx=True)
                    return
                if c == "s":
                    if not self.bateu_baixo:
                        self.pinca_motor = -1
                        self._emit_line(">> PINCA: DESCENDO / TRAVANDO", log_tx=True)
                    else:
                        self._emit_line("[BLOQUEADO] Base atingida!", log_tx=True)
                    return
                if c == "x":
                    self.pinca_motor = 0
                    self._emit_line(">> PINCA: PARADA", log_tx=True)
                    return
                if c == "p":
                    if not self.anti_balanco_ativo and (not self.calib_ok or self.mpu_falhou):
                        self._emit_line("[RECUSADO] Anti-balanco: MPU sem calibracao valida.", log_tx=True)
                        return
                    self.anti_balanco_ativo = not self.anti_balanco_ativo
                    self._emit_line(
                        ">> [PENDULO]: ANTI-BALANCO ATIVADO" if self.anti_balanco_ativo else ">> [PENDULO]: ANTI-BALANCO DESATIVADO",
                        log_tx=True,
                    )
                    return
                if c == "y":
                    if not self.yaw_ativo and (not self.calib_ok or self.mpu_falhou):
                        self._emit_line("[RECUSADO] Yaw: MPU sem calibracao valida.", log_tx=True)
                        return
                    self.yaw_ativo = not self.yaw_ativo
                    if not self.yaw_ativo:
                        self.yaw_manual = False
                        self.integral_yaw = 0.0
                        self.tz_cmd = 0.0
                        self.yaw_em_repouso = False
                    self._emit_line(
                        ">> [YAW]: ATIVADO (VISAO)" if self.yaw_ativo else ">> [YAW]: DESATIVADO",
                        log_tx=True,
                    )
                    return
                if c == "0":
                    self.desired_yaw = 0.0
                    self.integral_yaw = 0.0
                    self.yaw_em_repouso = False
                    self._emit_line(">> [YAW]: desired_yaw = 0", log_tx=True)
                    return
                if c in ("z", "Z"):
                    self._parada_geral_unlocked(">> [MPU]: Calibrando zero gravimetrico e gyro...")
                    self.calib_ok = True
                    self.mpu_falhou = False
                    self.desired_yaw = self.yaw_deg
                    self._emit_line(">> [MPU]: calibracao OK", log_tx=True)
                    return
                if c == "R":
                    for i, name in enumerate(GAIN_NAMES):
                        self._emit_line(f"GAIN,{i},{name},{self.gains[i]:.4f}", log_tx=False)
                    self._log("TX", "GAIN,0..10 enviados")
                    return
                if c == "e":
                    self._emit_line(
                        f">> [AS5600]: {self.enc_voltas:.2f} / {self.enc_voltas_max:.1f} voltas ({self.enc_pct:.1f}%)",
                        log_tx=True,
                    )
                    return
                if c == "t":
                    self._emit_line(f">> [PENDULO]: L medido = {self.L_m:.2f} m", log_tx=True)
                    return
                if c == "b":
                    self._emit_line(
                        f">> [ADC BAT]: V={self.v_batt:.2f}V (PA3) | I={self.i_batt:.2f}A (PA2)",
                        log_tx=True,
                    )
                    return

            # 4. Comandos parametrizados (E, L, G, B, <numero>)
            if cmd[0] == "E" and len(cmd) > 1:
                try:
                    val = float(cmd[1:])
                    if abs(val) < 1e-4:
                        self.enc_voltas = 0.0
                        self.enc_pct = 0.0
                        self._emit_line(">> [AS5600]: Contador zerado (0.00 voltas).", log_tx=True)
                    elif 0.05 < val <= 500.0:
                        self.enc_voltas_max = val
                        self.enc_pct = clamp((abs(self.enc_voltas) / val) * 100.0, 0.0, 100.0)
                        self._emit_line(f">> [AS5600]: Curso 100% ajustado para {val:.2f} voltas.", log_tx=True)
                except ValueError:
                    pass
                return

            if cmd[0] in ("L", "l") and len(cmd) > 1:
                try:
                    val = float(cmd[1:])
                    if 0.5 <= val <= 6.0:
                        self.L_m = val
                        self._emit_line(f">> [PENDULO]: L = {val:.2f} m", log_tx=True)
                except ValueError:
                    pass
                return

            if cmd[0] == "B" and len(cmd) > 1:
                try:
                    val = float(cmd[1:])
                    if 5.0 <= val <= 30.0:
                        self.v_batt_base = val
                        self.v_batt = val
                        self._emit_line(f">> [BAT]: Referencia calibrada para {val:.2f} V", log_tx=True)
                except ValueError:
                    pass
                return

            if cmd[0] == "G" and len(cmd) > 2:
                parts = cmd[1:].split()
                if len(parts) == 2:
                    try:
                        idx = int(parts[0])
                        val = float(parts[1])
                        if 0 <= idx < len(self.gains) and GAIN_MIN[idx] <= val <= GAIN_MAX[idx]:
                            self.gains[idx] = val
                            self._emit_line(f"GAIN,{idx},{GAIN_NAMES[idx]},{val:.4f}", log_tx=True)
                    except ValueError:
                        pass
                return

            # <numero>: incremento relativo no modo manual ou degrau relativo no modo clássico
            if cmd[0].isdigit() or cmd[0] in ("-", "+", "."):
                try:
                    ang = float(cmd)
                    if abs(ang) <= 360.0:
                        if self.yaw_manual:
                            self.desired_yaw = wrap180(self.desired_yaw + ang)
                        else:
                            self.yaw_deg = 0.0
                            self.desired_yaw = ang
                        self.integral_yaw = 0.0
                        self.yaw_em_repouso = False
                        self._emit_line(f">> NOVO ANGULO APLICADO: {self.desired_yaw:.2f}", log_tx=True)
                except ValueError:
                    pass
                return

    # ------------------------------------------------------------ controle do simulador

    def inject_impulse(self, fx: float = 0.0, fy: float = 0.0, tz: float = 0.0, duration_s: float = 0.45) -> None:
        with self._lock:
            self.ext_fx = fx
            self.ext_fy = fy
            self.ext_tz = tz
            self.ext_until_s = time.monotonic() + duration_s
            self._log("SIM", f"Perturbacao: Fx={fx:+.1f}N Fy={fy:+.1f}N Tz={tz:+.1f}N·m ({duration_s:.2f}s)")

    def set_mpu_fault(self, fault: bool) -> None:
        with self._lock:
            self.mpu_falhou = bool(fault)
            if self.mpu_falhou:
                self._parada_geral_unlocked("[FALHA] MPU sem resposta (simulado): malhas desligadas.")
            else:
                self._log("SIM", "MPU restaurada (rode 'z' ou calib OK)")

    def get_debug_state(self) -> dict:
        now = time.monotonic()
        with self._lock:
            age_ms = (now - self.ultimo_comando_polia_s) * 1000.0 if self.polia_em_movimento else 0.0
            return {
                "yaw_deg": round(self.yaw_deg, 2),
                "desired_yaw": round(self.desired_yaw, 2),
                "rate_z_dps": round(self.rate_z_dps, 2),
                "sx_deg": round(math.degrees(self.theta_x), 2),
                "sy_deg": round(math.degrees(self.theta_y), 2),
                "yaw_ativo": self.yaw_ativo,
                "yaw_manual": self.yaw_manual,
                "heading_mode": "manual" if (self.yaw_ativo and self.yaw_manual) else ("vision" if self.yaw_ativo else "off"),
                "anti_balanco_ativo": self.anti_balanco_ativo,
                "calib_ok": self.calib_ok,
                "mpu_falhou": self.mpu_falhou,
                "vision_fresh": self._vision_fresh_unlocked(now),
                "vision_bearing": round(self.vision_bearing, 2),
                "vision_D": round(self.vision_D, 2),
                "polia_em_movimento": self.polia_em_movimento,
                "polia_sentido": self.polia_sentido,
                "watchdog_timeout_ms": round(self.watchdog_timeout_ms, 0),
                "watchdog_age_ms": round(age_ms, 1),
                "watchdog_trips": self.watchdog_trips,
                "polia_rx_count": self.polia_rx_count,
                "polia_last_dt_ms": round(self.polia_last_dt_ms, 1),
                "enc_voltas": round(self.enc_voltas, 2),
                "enc_pct": round(self.enc_pct, 1),
                "pinca_pos": round(self.pinca_pos, 2),
                "corte_ativo": self.corte_ativo,
                "v_batt": round(self.v_batt, 2),
                "v_batt_base": round(self.v_batt_base, 2),
                "i_batt": round(self.i_batt, 2),
                "cmd_log": list(self.cmd_log)[-30:],
            }
