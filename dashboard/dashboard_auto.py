"""Unified PID Motor DC Dashboard (Live PID + Anti-Windup + D-Filter + Auto-Tuning)."""

import argparse
from collections import deque
import math
import sys
import time

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox, QVBoxLayout, QWidget

if __package__:
    from .config import (
        PID_GAIN_MAX, POLL_INTERVAL_MS, RPM_MIN,
        TUNE_MAX_RPM, TUNE_MAX_SECONDS, TUNE_MIN_RPM, WINDOW,
    )
    from .panels import AutoTunePanel, ConnectionBar, PidControlPanel, TelemetryPlotPanel
    from .relay_autotune import RelayTuneAnalysis
    from .serial_client import SerialClient
else:
    from config import (
        PID_GAIN_MAX, POLL_INTERVAL_MS, RPM_MIN,
        TUNE_MAX_RPM, TUNE_MAX_SECONDS, TUNE_MIN_RPM, WINDOW,
    )
    from panels import AutoTunePanel, ConnectionBar, PidControlPanel, TelemetryPlotPanel
    from relay_autotune import RelayTuneAnalysis
    from serial_client import SerialClient


class Dashboard(QWidget):
    def __init__(self, simulator=False):
        super().__init__()
        self.simulator_mode = simulator
        self.setWindowTitle("PID Motor DC - Dashboard")

        self.client = SerialClient()
        self.telemetry_seen = False
        self.connected_at = None
        self.t = deque(maxlen=WINDOW)
        self.sp = deque(maxlen=WINDOW)
        self.rpm = deque(maxlen=WINDOW)
        self.t0 = None

        self.tuning = False
        self.tune_acknowledged = False
        self.tuning_started = None
        self.last_tuning_telemetry = None
        self.tuning_analysis = None
        self.tuning_t = deque(maxlen=WINDOW)
        self.tuning_rpm = deque(maxlen=WINDOW)
        self.tuning_result = None
        self.tuning_pwm = 80

        root = QVBoxLayout(self)
        self.connBar = ConnectionBar()
        self.pidPanel = PidControlPanel()
        self.tunePanel = AutoTunePanel()
        self.plotPanel = TelemetryPlotPanel()

        root.addWidget(self.connBar)
        root.addWidget(self.pidPanel)
        root.addWidget(self.tunePanel)
        root.addWidget(self.plotPanel, 1)

        # Direct aliases for convenience and readability
        self.cbPort = self.connBar.cbPort
        self.btnConn = self.connBar.btnConn
        self.lblStatus = self.connBar.lblStatus

        self.kp = self.pidPanel.kp
        self.ki = self.pidPanel.ki
        self.kd = self.pidPanel.kd
        self.kb = self.pidPanel.kb
        self.tf = self.pidPanel.tf
        self.spControl = self.pidPanel.spControl
        self.btnApply = self.pidPanel.btnApply
        self.btnStart = self.pidPanel.btnStart
        self.btnStop = self.pidPanel.btnStop
        self.lblRpm = self.pidPanel.lblRpm

        self.tunePwm = self.tunePanel.tunePwm
        self.btnTune = self.tunePanel.btnTune
        self.btnCancelTune = self.tunePanel.btnCancelTune
        self.lblTuneStatus = self.tunePanel.lblTuneStatus
        self.lblTuneResult = self.tunePanel.lblTuneResult
        self.btnApplyTune = self.tunePanel.btnApplyTune
        self.btnDiscardTune = self.tunePanel.btnDiscardTune

        self.plot = self.plotPanel.plot
        self.cSp = self.plotPanel.cSp
        self.cRpm = self.plotPanel.cRpm
        self.cTune = self.plotPanel.cTune

        # --- signals ---
        self.connBar.btnRefresh.clicked.connect(self.refreshPorts)
        self.btnConn.clicked.connect(self.toggleConnect)

        self.btnApply.clicked.connect(self.applyAll)
        self.btnStart.clicked.connect(self.start)
        self.btnStop.clicked.connect(self.stop)

        self.spControl.setpointSent.connect(self.sendSetpoint)
        self.kp.valueChanged.connect(lambda v: self._send_param("KP", v, 4))
        self.ki.valueChanged.connect(lambda v: self._send_param("KI", v, 4))
        self.kd.valueChanged.connect(lambda v: self._send_param("KD", v, 4))
        self.kb.valueChanged.connect(lambda v: self._send_param("KB", v, 4))
        self.tf.valueChanged.connect(lambda v: self._send_param("TF", v, 4))

        self.btnTune.clicked.connect(self.start_tuning)
        self.btnCancelTune.clicked.connect(self.cancel_tuning)
        self.btnApplyTune.clicked.connect(self.apply_tuning_result)
        self.btnDiscardTune.clicked.connect(self.discard_tuning_result)

        # Polling serial at 50 Hz
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(POLL_INTERVAL_MS)

        self.refreshPorts()

    # ---------- koneksi ----------
    def refreshPorts(self):
        self.cbPort.clear()
        for port in self.client.list_ports(self.simulator_mode):
            self.cbPort.addItem(port)

    def toggleConnect(self):
        if self.client.is_connected:
            if self.tuning:
                try:
                    self.send("STOP")
                    self._set_tuning_state("Idle")
                except Exception as e:
                    self.lblStatus.setText(f"Error serial saat Stop: {e}")
                    self._set_tuning_state("Failed", "gagal menghentikan tuning")
            self.client.disconnect()
            self.btnConn.setText("Connect")
            self.lblStatus.setText("Terputus")
            self.telemetry_seen = False
            self.connected_at = None
            self.pidPanel.reset_indicators()
            self._set_tuning_state("Idle")
            return

        port_name = self.cbPort.currentText()
        if not port_name:
            self.lblStatus.setText("Pilih port terlebih dahulu")
            return
        try:
            mode = self.client.connect(port_name)
            self.connected_at = time.monotonic()
            if mode == "simulator":
                self.lblStatus.setText("Terhubung (SIMULATOR motor DC)")
            else:
                self.lblStatus.setText("Terhubung (tunggu ~2 s, board reset)")
            self.btnConn.setText("Disconnect")
            self.telemetry_seen = False
            self._set_tuning_state("Idle")
            self.t.clear()
            self.sp.clear()
            self.rpm.clear()
            self.t0 = None
            self.cSp.setData([], [])
            self.cRpm.setData([], [])
            self.cTune.setData([], [])
            self.pidPanel.reset_indicators()
        except Exception as e:
            self.lblStatus.setText(f"Gagal: {e}")

    def closeEvent(self, event):
        self.timer.stop()
        if self.tuning:
            try:
                self.send("STOP")
            except Exception as e:
                self.lblStatus.setText(f"Error serial saat menutup tuning: {e}")
        self.client.disconnect()
        event.accept()

    def _handle_serial_error(self, message):
        """Disconnect cleanly on fatal serial error so UI never freezes or spams tracebacks."""
        was_tuning = self.tuning
        self.client.disconnect()
        self.btnConn.setText("Connect")
        self.telemetry_seen = False
        self.connected_at = None
        self.pidPanel.reset_indicators()
        if was_tuning:
            self._set_tuning_state("Failed", "koneksi serial terputus")
        else:
            self._set_tuning_state("Idle")
        self.lblStatus.setText(f"Koneksi terputus ({message})")

    def send(self, cmd):
        self.send_batch([cmd])

    def send_batch(self, cmds):
        if self.client.is_connected and cmds:
            try:
                self.client.send_batch(cmds)
            except Exception as e:
                self._handle_serial_error(e)

    def _send_param(self, prefix, value, decimals=4):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        self.send(f"{prefix} {value:.{decimals}f}")

    def sendSetpoint(self, value):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        self.send(f"SP {int(value)}")

    # ---------- state auto-tuning ----------
    def _set_tuning_state(self, state, detail=""):
        self.tuning = state == "Tuning"
        self.lblTuneStatus.setText(state + (f": {detail}" if detail else ""))
        if self.tuning:
            self.lblTuneStatus.setStyleSheet(
                "background:#f1c40f;color:#222;font-weight:bold;padding:3px;"
            )
        elif state == "Completed":
            self.lblTuneStatus.setStyleSheet(
                "background:#27ae60;color:white;font-weight:bold;padding:3px;"
            )
        elif state == "Failed":
            self.lblTuneStatus.setStyleSheet(
                "background:#c0392b;color:white;font-weight:bold;padding:3px;"
            )
        else:
            self.lblTuneStatus.setStyleSheet("")

        connected_ready = self.client.is_connected and self.telemetry_seen
        self.btnTune.setEnabled(not self.tuning and connected_ready)
        self.btnCancelTune.setEnabled(self.tuning)
        has_result = self.tuning_result is not None
        self.btnApplyTune.setEnabled(has_result and not self.tuning and connected_ready)
        self.btnDiscardTune.setEnabled(has_result and not self.tuning)

        waiting_for_board = self.client.is_connected and not self.telemetry_seen
        self.pidPanel.set_controls_enabled(not self.tuning and not waiting_for_board)
        self.tunePwm.setEnabled(not self.tuning)

    def start_tuning(self):
        if not self.client.is_connected or not self.telemetry_seen or self.tuning:
            self.lblTuneStatus.setText("Failed: tunggu koneksi dan telemetri board")
            return
        setpoint = self.spControl.value()
        if not TUNE_MIN_RPM <= setpoint <= TUNE_MAX_RPM:
            QMessageBox.warning(
                self,
                "Setpoint tidak aman",
                f"Auto-tuning memerlukan setpoint {TUNE_MIN_RPM}..{TUNE_MAX_RPM} RPM.",
            )
            return

        self.tuning_pwm = self.tunePwm.value()
        self.tuning_analysis = RelayTuneAnalysis(setpoint, self.tuning_pwm)
        self.tuning_t.clear()
        self.tuning_rpm.clear()
        self.tuning_result = None
        self.lblTuneResult.setText("Mengumpulkan osilasi dari RPM aktual hardware...")
        self.tuning_started = time.monotonic()
        self.last_tuning_telemetry = self.tuning_started
        self.tune_acknowledged = False
        self._set_tuning_state("Tuning")
        self.send(f"TUNE START {setpoint} {self.tuning_pwm}")
        if not self.client.is_connected:
            self._set_tuning_state("Failed", "gagal mengirim perintah")

    def cancel_tuning(self):
        if not self.tuning:
            return
        self.send("TUNE STOP")
        if not self.client.is_connected:
            return
        self._set_tuning_state("Idle", "dibatalkan")
        self.cTune.setData([], [])

    def _finish_tuning_failed(self, reason):
        self.send("TUNE STOP")
        self._set_tuning_state("Failed", reason)
        self.lblTuneResult.setText(f"Tuning gagal: {reason}. Parameter PID tidak diubah.")
        self.cTune.setData([], [])

    def _handle_tuning_sample(self, timestamp, rpm):
        if not self.tuning:
            return

        now = time.monotonic()
        self.last_tuning_telemetry = now
        elapsed = now - self.tuning_started
        if elapsed > TUNE_MAX_SECONDS:
            self._finish_tuning_failed("timeout 90 detik")
            return
        if not self.tune_acknowledged:
            if elapsed > 1.5:
                self._finish_tuning_failed("firmware tidak mengonfirmasi mode relay")
            return
        if not math.isfinite(rpm):
            self._finish_tuning_failed("pembacaan RPM tidak valid")
            return
        if abs(rpm) > TUNE_MAX_RPM:
            self._finish_tuning_failed(f"batas aman RPM terlampaui ({rpm:.0f})")
            return

        self.tuning_t.append(timestamp)
        self.tuning_rpm.append(rpm)
        self.cTune.setData(list(self.tuning_t), list(self.tuning_rpm))
        result = self.tuning_analysis.add_sample(timestamp, rpm)
        if result is None:
            return
        if any(result[key] > PID_GAIN_MAX for key in ("kp", "ki", "kd")):
            self._finish_tuning_failed(
                f"gain hasil di luar rentang dashboard (0..{int(PID_GAIN_MAX)})"
            )
            return

        self.tuning_result = result
        duration = elapsed
        self._set_tuning_state("Completed")
        self.lblTuneResult.setText(
            f"Ku={result['ku']:.4f} PWM/RPM | Pu={result['pu']:.3f} s | "
            f"Kp={result['kp']:.3f} | Ki={result['ki']:.3f} | "
            f"Kd={result['kd']:.3f} | Waktu={duration:.1f} s | Berhasil"
        )
        self.send("TUNE STOP")
        if not self.client.is_connected:
            self.tuning_result = None
            self._set_tuning_state("Failed", "gagal menghentikan relay")
            self.lblTuneResult.setText(
                "Tuning gagal: relay tidak dapat dihentikan; parameter tidak diterapkan."
            )

    def _handle_firmware_status(self, line):
        parts = line.split(",")
        if parts == ["A", "TUNING"] and self.tuning:
            self.tune_acknowledged = True
            return
        if len(parts) == 3 and parts[0] == "F" and parts[1] == "TUNE":
            if self.tuning:
                self._set_tuning_state("Failed", parts[2].lower())
                self.lblTuneResult.setText(
                    f"Tuning gagal: {parts[2].lower()}. Parameter PID tidak diubah."
                )
                self.cTune.setData([], [])

    # ---------- aksi PID ----------
    def _pid_commands(self, include_sp=True, reset_state=False):
        cmds = [
            f"KP {self.kp.value():.4f}",
            f"KI {self.ki.value():.4f}",
            f"KD {self.kd.value():.4f}",
            f"KB {self.kb.value():.4f}",
            f"TF {self.tf.value():.4f}",
        ]
        if reset_state:
            cmds.append("RST")
        if include_sp:
            cmds.append(f"SP {self.spControl.value()}")
        return cmds

    def applyAll(self, *_):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        self.send_batch(self._pid_commands(include_sp=True))

    def apply_tuning_result(self):
        if not self.tuning_result:
            return
        if not self.client.is_connected or not self.telemetry_seen:
            QMessageBox.warning(
                self, "Board tidak terhubung",
                "Hubungkan board sebelum menerapkan parameter.",
            )
            return
        result = self.tuning_result
        for widget, value in (
            (self.kp, result["kp"]),
            (self.ki, result["ki"]),
            (self.kd, result["kd"]),
        ):
            widget.blockSignals(True)
            widget.setValue(value)
            widget.blockSignals(False)
        self.send_batch(self._pid_commands(include_sp=True, reset_state=True))
        self.lblTuneResult.setText(self.lblTuneResult.text() + " | Parameter diterapkan")
        self.tuning_result = None
        self._set_tuning_state("Completed")

    def discard_tuning_result(self):
        self.tuning_result = None
        self._set_tuning_state("Idle", "hasil dibuang")
        self.lblTuneResult.setText("Hasil tuning dibuang; parameter PID tidak berubah.")
        self.cTune.setData([], [])

    def start(self):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        cmds = self._pid_commands(include_sp=True)
        cmds.append("MODE 1")
        self.send_batch(cmds)

    def stop(self):
        was_tuning = self.tuning
        self.send("STOP")
        if was_tuning and self.client.is_connected:
            self._set_tuning_state("Idle", "dihentikan")
            self.cTune.setData([], [])
        self.spControl.set_value_silent(RPM_MIN)

    # ---------- baca telemetri ----------
    def poll(self):
        if not self.client.is_connected:
            return

        tx_err = self.client.pop_error()
        if tx_err:
            self._handle_serial_error(tx_err)
            return

        try:
            samples, statuses = self.client.poll()
        except Exception as e:
            self._handle_serial_error(e)
            return

        for status_line in statuses:
            self._handle_firmware_status(status_line)

        last_sample = None
        first_telemetry = False
        for sample in samples:
            if self.t0 is None:
                self.t0 = sample.time_s
            rel_t = sample.time_s - self.t0
            self.t.append(rel_t)
            self.sp.append(sample.setpoint)
            self.rpm.append(sample.rpm)
            if not self.telemetry_seen:
                first_telemetry = True
            self.telemetry_seen = True
            last_sample = sample
            self._handle_tuning_sample(rel_t, sample.rpm)

        if first_telemetry and not self.tuning:
            self._set_tuning_state("Idle")

        if last_sample is not None:
            self.cSp.setData(list(self.t), list(self.sp))
            self.cRpm.setData(list(self.t), list(self.rpm))
            self.pidPanel.update_indicators(last_sample.rpm, last_sample.pwm, last_sample.saturated)
            if not self.tuning:
                self.spControl.sync_from_hardware(last_sample.setpoint)
                self.lblStatus.setText("Terhubung")
        elif (
            not self.telemetry_seen
            and not self.client.is_simulator
            and self.connected_at is not None
            and time.monotonic() - self.connected_at > 4.0
        ):
            self.lblStatus.setText(
                "Belum ada telemetri! Periksa port COM & pastikan SERIAL_MODE 2 ter-upload."
            )

        if self.tuning and time.monotonic() - self.last_tuning_telemetry > 1.5:
            self._finish_tuning_failed("telemetri/sensor terputus")


def main(argv=None):
    parser = argparse.ArgumentParser(description="PID Motor DC Dashboard")
    parser.add_argument(
        "--sim",
        "--simulator",
        action="store_true",
        help="Jalankan dengan motor DC virtual; tidak memerlukan firmware atau motor.",
    )
    args = parser.parse_args(argv)

    app = QApplication([sys.argv[0]])
    window = Dashboard(simulator=args.sim)
    window.resize(940, 680)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
