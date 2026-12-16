import math
import time

if __package__:
    from .config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TUNE_MAX_PWM, TUNE_MIN_PWM, TUNE_MIN_RPM,
        clamp,
    )
else:
    from config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TUNE_MAX_PWM, TUNE_MIN_PWM, TUNE_MIN_RPM,
        clamp,
    )


class MotorSimulatorSerial:
    """Fake pyserial device with first-order DC motor + full PID/Anti-Windup/D-Filter model."""

    BAUD = 115200

    def __init__(self, timeout=0):
        del timeout
        self.in_buffer = bytearray()
        self.last_update = time.monotonic()
        self.sim_elapsed_ms = 0
        self.seq = 0
        self.tuning = False
        self.tuning_setpoint = 0.0
        self.tuning_pwm = 0
        self.relay_high = True
        self.tune_saved_pid_mode = False
        self.tune_saved_setpoint = 0.0

        self.rpm = 0.0
        self.setpoint = 0.0
        self.output_pct = 0
        self.pid_mode = False
        self.saturated = False
        self.closed = False
        self.noise_phase = 0.0

        self.kp = KP_DEFAULT
        self.ki = KI_DEFAULT
        self.kd = KD_DEFAULT
        self.kb = KB_DEFAULT
        self.tf = TF_DEFAULT
        self.integ = 0.0
        self.prev_meas = 0.0
        self.d_filt = 0.0

    @property
    def in_waiting(self):
        if self.closed:
            return 0
        now = time.monotonic()
        elapsed = now - self.last_update
        if elapsed >= 0.020:
            count = min(5, int(elapsed / 0.020))
            for _ in range(count):
                self._update(0.020)
            self.last_update += count * 0.020
        return len(self.in_buffer)

    def read(self, size=-1):
        if size < 0 or size > len(self.in_buffer):
            size = len(self.in_buffer)
        data = bytes(self.in_buffer[:size])
        del self.in_buffer[:size]
        return data

    def write(self, data):
        if isinstance(data, str):
            data = data.encode()
        text = data.decode(errors="ignore")
        for raw_line in text.splitlines():
            self._handle_command(raw_line.strip())
        return len(data)

    def _reset_pid_state(self):
        self.integ = 0.0
        self.d_filt = 0.0
        self.prev_meas = self.rpm
        self.saturated = False

    def _handle_command(self, command):
        if not command:
            return
        if command == "CFG":
            self._append_line(
                f"C,{self.kp:.4f},{self.ki:.4f},{self.kd:.4f},{self.kb:.4f},{self.tf:.4f}"
            )
            return

        if command == "TUNE STOP":
            if self.tuning:
                self.tuning = False
                self._reset_pid_state()
                self.setpoint = clamp(self.tune_saved_setpoint, RPM_MIN, RPM_MAX)
                self.pid_mode = self.tune_saved_pid_mode
                if not self.pid_mode:
                    self.output_pct = 0
                self._append_line("A,IDLE")
            return

        if command.startswith("TUNE START "):
            parts = command.split()
            if len(parts) == 4:
                try:
                    req_sp = float(parts[2])
                    req_pwm = int(round(float(parts[3])))
                except ValueError:
                    self._append_line("F,TUNE,INVALID")
                    return
                if (
                    self.tuning
                    or not math.isfinite(req_sp)
                    or not (TUNE_MIN_RPM <= req_sp <= RPM_MAX)
                    or not (TUNE_MIN_PWM <= req_pwm <= TUNE_MAX_PWM)
                ):
                    self._append_line("F,TUNE,INVALID")
                    return
                self.tune_saved_pid_mode = self.pid_mode
                self.tune_saved_setpoint = self.setpoint
                self.tuning_setpoint = req_sp
                self.tuning_pwm = req_pwm
                self.tuning = True
                self.pid_mode = False
                self.relay_high = True
                self._reset_pid_state()
                self.output_pct = self.tuning_pwm
                self._append_line("A,TUNING")
            else:
                self._append_line("F,TUNE,INVALID")
            return

        if self.tuning and command != "STOP":
            return

        if command == "STOP":
            self.tuning = False
            self.pid_mode = False
            self.setpoint = 0.0
            self.output_pct = 0
            self._reset_pid_state()
            self._append_line("A,IDLE")
            return

        if command == "RST":
            self._reset_pid_state()
            return

        parts = command.split(None, 1)
        if len(parts) != 2:
            return
        key, raw_val = parts
        try:
            val = float(raw_val)
        except ValueError:
            return
        if not math.isfinite(val):
            return

        if key == "KP":
            self.kp = clamp(val, PID_GAIN_MIN, PID_GAIN_MAX)
        elif key == "KI":
            self.ki = clamp(val, PID_GAIN_MIN, PID_GAIN_MAX)
        elif key == "KD":
            self.kd = clamp(val, PID_GAIN_MIN, PID_GAIN_MAX)
        elif key == "KB":
            self.kb = clamp(val, KB_MIN, KB_MAX)
        elif key == "TF":
            self.tf = clamp(val, TF_MIN, TF_MAX)
            if not self.pid_mode:
                self.d_filt = 0.0
                self.prev_meas = self.rpm
        elif key == "SP":
            self.setpoint = clamp(val, RPM_MIN, RPM_MAX)
            if not self.pid_mode:
                self._reset_pid_state()
                self.pid_mode = True
        elif key == "MODE":
            self._reset_pid_state()
            self.pid_mode = (val != 0.0)
            if not self.pid_mode:
                self.output_pct = 0

    def close(self):
        self.closed = True

    def reset_input_buffer(self):
        self.in_buffer.clear()

    def _append_line(self, line):
        self.in_buffer.extend((line + "\n").encode())

    def _update(self, dt):
        if self.tuning:
            self.saturated = False
            hyst = max(6.0, self.tuning_setpoint * 0.08)
            if self.relay_high and self.rpm >= self.tuning_setpoint + hyst:
                self.relay_high = False
                self.output_pct = 0
            elif not self.relay_high and self.rpm <= self.tuning_setpoint - hyst:
                self.relay_high = True
                self.output_pct = self.tuning_pwm
            target = float(self.tuning_pwm if self.relay_high else 0)
        elif self.pid_mode:
            e = self.setpoint - self.rpm
            d_raw = -(self.rpm - self.prev_meas) / dt
            self.prev_meas = self.rpm
            alpha = 1.0 if self.tf <= 0.0 else (dt / (self.tf + dt))
            self.d_filt += alpha * (d_raw - self.d_filt)

            u_raw = self.kp * e + self.integ + self.kd * self.d_filt
            u = clamp(u_raw, -float(PWM_MAX), float(PWM_MAX))
            self.saturated = (u != u_raw) or (abs(u_raw) >= PWM_MAX)

            if self.kb > 0.0:
                self.integ += (self.ki * e + self.kb * (u - u_raw)) * dt
            elif not self.saturated or (u_raw > PWM_MAX and e < 0.0) or (u_raw < -PWM_MAX and e > 0.0):
                self.integ += self.ki * e * dt
            self.integ = clamp(self.integ, -float(PWM_MAX), float(PWM_MAX))
            target = u
        else:
            self._reset_pid_state()
            target = 0.0
            self.output_pct = 0

        target_rpm = clamp(target * 4.0, -float(RPM_MAX), float(RPM_MAX))
        tau = 0.50
        self.rpm += (target_rpm - self.rpm) * (dt / tau)
        self.rpm = clamp(self.rpm, -float(RPM_MAX), float(RPM_MAX))
        self.output_pct = int(round(target))

        self.noise_phase += dt
        noise = 0.25 * math.sin(2 * math.pi * 1.7 * self.noise_phase)
        measured_rpm = clamp(self.rpm + noise, -float(RPM_MAX), float(RPM_MAX))

        self.sim_elapsed_ms += int(round(dt * 1000))
        self.seq += 1
        displayed_setpoint = self.tuning_setpoint if self.tuning else self.setpoint
        sat_flag = 1 if (self.pid_mode and not self.tuning and self.saturated) else 0
        self._append_line(
            f"T,{self.sim_elapsed_ms},{displayed_setpoint:.1f},{measured_rpm:.2f},{self.output_pct},{sat_flag},{self.seq}"
        )
