import sys
import math
import time
from collections import deque

import serial
import serial.tools.list_ports
import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QComboBox, QPushButton, QLabel, QDoubleSpinBox, QSpinBox, QMessageBox
)

if __package__:
    from .relay_autotune import RelayTuneAnalysis
else:
    from relay_autotune import RelayTuneAnalysis

BAUD = 115200
WINDOW = 500            # 500 sampel x 20 ms = 10 detik terakhir
TUNE_MAX_SECONDS = 90
TUNE_MAX_RPM = 200
TUNE_MIN_RPM = 30
TUNE_MIN_PWM = 10
TUNE_MAX_PWM = 120


class Dashboard(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PID Motor DC - Dashboard")
        self.ser = None
        self.buf = b""
        self.telemetry_seen = False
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

        # --- baris koneksi ---
        row = QHBoxLayout()
        self.cbPort = QComboBox()
        btnRefresh = QPushButton("Refresh")
        self.btnConn = QPushButton("Connect")
        self.lblStatus = QLabel("Belum terhubung")
        row.addWidget(QLabel("Port:"))
        row.addWidget(self.cbPort)
        row.addWidget(btnRefresh)
        row.addWidget(self.btnConn)
        row.addWidget(self.lblStatus, 1)
        root.addLayout(row)

        # --- parameter PID ---
        grid = QGridLayout()
        self.kp = QDoubleSpinBox(); self.kp.setDecimals(3); self.kp.setRange(0, 100); self.kp.setSingleStep(0.1); self.kp.setValue(0.5)
        self.ki = QDoubleSpinBox(); self.ki.setDecimals(3); self.ki.setRange(0, 100); self.ki.setSingleStep(0.1); self.ki.setValue(1.0)
        self.kd = QDoubleSpinBox(); self.kd.setDecimals(3); self.kd.setRange(0, 100); self.kd.setSingleStep(0.01); self.kd.setValue(0.0)
        self.spBox = QSpinBox(); self.spBox.setRange(-3000, 3000); self.spBox.setSingleStep(10); self.spBox.setValue(0)
        for i, (name, w) in enumerate([("Kp", self.kp), ("Ki", self.ki), ("Kd", self.kd), ("Setpoint (RPM)", self.spBox)]):
            grid.addWidget(QLabel(name), 0, i)
            grid.addWidget(w, 1, i)
        root.addLayout(grid)

        # --- tombol aksi ---
        row2 = QHBoxLayout()
        self.btnApply = QPushButton("Apply PID + SP")
        # btnStart = QPushButton("START (mode PID)")
        btnStop = QPushButton("STOP")
        btnStop.setStyleSheet("background:#c0392b;color:white;font-weight:bold;")
        row2.addWidget(self.btnApply)
        # row2.addWidget(btnStart)
        row2.addWidget(btnStop)
        root.addLayout(row2)

        # --- relay auto-tuning ---
        tuneRow = QHBoxLayout()
        self.tunePwm = QSpinBox()
        self.tunePwm.setRange(TUNE_MIN_PWM, TUNE_MAX_PWM)
        self.tunePwm.setValue(self.tuning_pwm)
        self.btnTune = QPushButton("AUTO TUNING")
        self.btnCancelTune = QPushButton("Cancel Tuning")
        self.btnCancelTune.setEnabled(False)
        self.lblTuneStatus = QLabel("Idle")
        self.lblTuneResult = QLabel("Belum ada hasil tuning")
        tuneRow.addWidget(self.btnTune)
        tuneRow.addWidget(self.btnCancelTune)
        tuneRow.addWidget(QLabel("Relay high PWM (10..120):"))
        tuneRow.addWidget(self.tunePwm)
        tuneRow.addWidget(QLabel("Tuning:"))
        tuneRow.addWidget(self.lblTuneStatus, 1)
        root.addLayout(tuneRow)
        resultRow = QHBoxLayout()
        self.btnApplyTune = QPushButton("Apply Parameters")
        self.btnDiscardTune = QPushButton("Discard")
        self.btnApplyTune.setEnabled(False)
        self.btnDiscardTune.setEnabled(False)
        self.btnTune.setEnabled(False)
        resultRow.addWidget(self.lblTuneResult, 1)
        resultRow.addWidget(self.btnApplyTune)
        resultRow.addWidget(self.btnDiscardTune)
        root.addLayout(resultRow)

        # --- tampilan RPM ---
        self.lblRpm = QLabel("RPM: -")
        self.lblRpm.setStyleSheet("font-size:28px;font-weight:bold;")
        root.addWidget(self.lblRpm)

        # --- grafik ---
        self.plot = pg.PlotWidget()
        self.plot.setLabel("left", "RPM")
        self.plot.setLabel("bottom", "Waktu (s)")
        self.plot.showGrid(x=True, y=True)
        self.plot.addLegend()
        self.cSp = self.plot.plot(pen=pg.mkPen("y", width=2, style=pg.QtCore.Qt.DashLine), name="Setpoint")
        self.cRpm = self.plot.plot(pen=pg.mkPen("c", width=2), name="RPM")
        self.cTune = self.plot.plot(pen=pg.mkPen("#e67e22", width=2), name="Respons tuning")
        root.addWidget(self.plot, 1)

        # --- sinyal ---
        btnRefresh.clicked.connect(self.refreshPorts)
        self.btnConn.clicked.connect(self.toggleConnect)
        self.btnApply.clicked.connect(self.applyAll)
        # btnStart.clicked.connect(self.start)
        btnStop.clicked.connect(self.stop)
        self.btnTune.clicked.connect(self.start_tuning)
        self.btnCancelTune.clicked.connect(self.cancel_tuning)
        self.btnApplyTune.clicked.connect(self.apply_tuning_result)
        self.btnDiscardTune.clicked.connect(self.discard_tuning_result)
         # live tuning: setiap perubahan nilai langsung dikirim ke board
        for w in (self.kp, self.ki, self.kd, self.spBox):
            w.setKeyboardTracking(False)   # kirim saat Enter / panah / klik di luar
            w.valueChanged.connect(self.applyAll)

        # polling serial tiap 20 ms (cukup untuk telemetri 50 Hz)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(20)

        self.refreshPorts()

    # ---------- koneksi ----------
    def refreshPorts(self):
        self.cbPort.clear()
        for p in serial.tools.list_ports.comports():
            self.cbPort.addItem(p.device)

    def toggleConnect(self):
        if self.ser:
            if self.tuning:
                try:
                    self.send("STOP")
                    self._set_tuning_state("Idle")
                except Exception as e:
                    self.lblStatus.setText(f"Error serial saat Stop: {e}")
                    self._set_tuning_state("Failed", "gagal menghentikan tuning")
            self.ser.close()
            self.ser = None
            self.btnConn.setText("Connect")
            self.lblStatus.setText("Terputus")
            self.telemetry_seen = False
            self._set_tuning_state("Idle")
            return
        try:
            self.ser = serial.Serial(self.cbPort.currentText(), BAUD, timeout=0)
            self.btnConn.setText("Disconnect")
            self.lblStatus.setText("Terhubung (tunggu ~2 s, board reset)")
            self.telemetry_seen = False
            self._set_tuning_state("Idle")
            self.t.clear(); self.sp.clear(); self.rpm.clear()
            self.t0 = None
            self.buf = b""
        except Exception as e:
            self.lblStatus.setText(f"Gagal: {e}")

    def closeEvent(self, event):
        if self.tuning:
            try:
                self.send("STOP")
            except Exception as e:
                self.lblStatus.setText(f"Error serial saat menutup tuning: {e}")
        if self.ser:
            self.ser.close()
            self.ser = None
        event.accept()

    def send(self, cmd):
        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
            except Exception as e:
                self.lblStatus.setText(f"Error serial: {e}")
                raise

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

        self.btnTune.setEnabled(
            not self.tuning and self.ser is not None and self.telemetry_seen
        )
        self.btnCancelTune.setEnabled(self.tuning)
        has_result = self.tuning_result is not None
        self.btnApplyTune.setEnabled(
            has_result and not self.tuning and self.ser is not None and self.telemetry_seen
        )
        self.btnDiscardTune.setEnabled(has_result and not self.tuning)
        for widget in (self.kp, self.ki, self.kd, self.spBox, self.tunePwm):
            widget.setEnabled(not self.tuning)
        if hasattr(self, "btnApply"):
            self.btnApply.setEnabled(not self.tuning)

    def start_tuning(self):
        if not self.ser or not self.telemetry_seen or self.tuning:
            self.lblTuneStatus.setText("Failed: tunggu koneksi dan telemetri board")
            return
        setpoint = self.spBox.value()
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
        try:
            self.send(f"TUNE START {setpoint} {self.tuning_pwm}")
        except Exception as e:
            self.lblStatus.setText(f"Error serial: {e}")
            self._set_tuning_state("Failed", "gagal mengirim perintah")
            return

    def cancel_tuning(self):
        if self.tuning:
            try:
                self.send("TUNE STOP")
            except Exception as e:
                try:
                    self.send("STOP")
                except Exception as stop_error:
                    self.lblStatus.setText(f"Error serial saat Stop: {stop_error}")
                self._set_tuning_state("Failed", "gagal mengirim Cancel")
                self.lblTuneResult.setText(
                    f"Tuning gagal: perintah Cancel tidak terkirim ({e})."
                )
                return
            self._set_tuning_state("Idle", "dibatalkan")
            self.cTune.setData([], [])

    def _finish_tuning_failed(self, reason):
        try:
            self.send("TUNE STOP")
        except Exception as e:
            self.lblStatus.setText(f"Error serial saat menghentikan tuning: {e}")
            try:
                self.send("STOP")
            except Exception as stop_error:
                self.lblStatus.setText(f"Error serial saat Stop: {stop_error}")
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
        if any(result[key] > 100 for key in ("kp", "ki", "kd")):
            self._finish_tuning_failed("gain hasil di luar rentang dashboard (0..100)")
            return

        self.tuning_result = result
        duration = elapsed
        self._set_tuning_state("Completed")
        self.lblTuneResult.setText(
            f"Ku={result['ku']:.4f} PWM/RPM | Pu={result['pu']:.3f} s | "
            f"Kp={result['kp']:.3f} | Ki={result['ki']:.3f} | "
            f"Kd={result['kd']:.3f} | Waktu={duration:.1f} s | Berhasil"
        )
        try:
            self.send("TUNE STOP")
        except Exception as e:
            self.tuning_result = None
            try:
                self.send("STOP")
            except Exception as stop_error:
                self.lblStatus.setText(f"Error serial saat Stop: {stop_error}")
            self._set_tuning_state("Failed", "gagal menghentikan relay")
            self.lblTuneResult.setText(
                f"Tuning gagal: relay tidak dapat dihentikan ({e}); parameter tidak diterapkan."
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

    # ---------- aksi ----------
    # def applyAll(self):
    #     self.send(f"KP {self.kp.value():.4f}")
    #     self.send(f"KI {self.ki.value():.4f}")
    #     self.send(f"KD {self.kd.value():.4f}")
    #     self.send(f"SP {self.spBox.value()}")

    def applyAll(self, *_):
        if self.tuning:
            return
        self.send(f"KP {self.kp.value():.4f}")
        self.send(f"KI {self.ki.value():.4f}")
        self.send(f"KD {self.kd.value():.4f}")
        self.send(f"SP {self.spBox.value()}")   # SP otomatis mengaktifkan PID

    def apply_tuning_result(self):
        if not self.tuning_result:
            return
        if not self.ser or not self.telemetry_seen:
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
        self.applyAll()
        self.lblTuneResult.setText(self.lblTuneResult.text() + " | Parameter diterapkan")
        self.tuning_result = None
        self._set_tuning_state("Completed")

    def discard_tuning_result(self):
        self.tuning_result = None
        self._set_tuning_state("Idle", "hasil dibuang")
        self.lblTuneResult.setText("Hasil tuning dibuang; parameter PID tidak berubah.")
        self.cTune.setData([], [])
        
    def start(self):
        self.applyAll()
        self.send("MODE 1")

    def stop(self):
        was_tuning = self.tuning
        try:
            self.send("STOP")
        except Exception as e:
            self.lblStatus.setText(f"Error serial saat Stop: {e}")
            if was_tuning:
                self._set_tuning_state("Failed", "gagal mengirim Stop")
        else:
            if was_tuning:
                self._set_tuning_state("Idle", "dihentikan")
                self.cTune.setData([], [])
        self.spBox.blockSignals(True)           # jangan memicu applyAll lagi
        self.spBox.setValue(0)
        self.spBox.blockSignals(False)


    # def stop(self):
    #     self.send("STOP")

    # ---------- baca telemetri ----------
    def poll(self):
        if not self.ser:
            return
        try:
            n = self.ser.in_waiting
            if n:
                self.buf += self.ser.read(n)
        except Exception as e:
            self.lblStatus.setText(f"Error serial: {e}")
            return

        updated = False
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            parts = line.decode(errors="ignore").strip().split(",")
            if parts[0] in ("A", "F"):
                self._handle_firmware_status(",".join(parts))
                continue
            if len(parts) == 5 and parts[0] == "T":
                try:
                    ms = float(parts[1]) / 1000.0
                    sp = float(parts[2])
                    rpm = float(parts[3])
                except ValueError:
                    continue
                if self.t0 is None:
                    self.t0 = ms
                self.t.append(ms - self.t0)
                self.sp.append(sp)
                self.rpm.append(rpm)
                self.telemetry_seen = True
                if not self.tuning:
                    self.btnTune.setEnabled(True)
                    self.btnApplyTune.setEnabled(self.tuning_result is not None)
                    self.btnDiscardTune.setEnabled(self.tuning_result is not None)
                updated = True
                self._handle_tuning_sample(ms - self.t0, rpm)

        if updated:
            self.cSp.setData(list(self.t), list(self.sp))
            self.cRpm.setData(list(self.t), list(self.rpm))
            self.lblRpm.setText(f"RPM: {self.rpm[-1]:.0f}")
            if not self.tuning:
                self.lblStatus.setText("Terhubung")

        if self.tuning and time.monotonic() - self.last_tuning_telemetry > 1.5:
            self._finish_tuning_failed("telemetri/sensor terputus")


if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = Dashboard()
    w.resize(900, 600)
    w.show()
    sys.exit(app.exec())