"""Unified PID Motor DC Dashboard (Live PID + Auto/Manual AW & D-Filter + Auto-Tuning)."""

import argparse
from collections import deque
import json
import math
import sys
import time

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QMessageBox, QTabWidget, QVBoxLayout, QWidget

if __package__:
    from .config import (
        BUFFER_MAX_SAMPLES, GAP_THRESHOLD_SEC,
        N_DEFAULT, N_MAX, N_MIN,
        PID_GAIN_MAX, PID_GAIN_MIN, POLL_INTERVAL_MS,
        RENDER_INTERVAL_MS, RPM_MIN, SETTINGS_PATH,
        TT_DEFAULT, TT_MAX, TT_MIN,
        TUNE_BUFFER_MAX, TUNE_MAX_RPM, TUNE_MAX_SECONDS, TUNE_MIN_RPM,
        clamp, compute_auto_anti_windup, compute_filter_tf_from_n,
        kb_to_tt, tt_to_kb,
    )
    from .panels import (
        AntiWindupFilterPanel, AutoTunePanel, ConnectionBar,
        PidControlPanel, TelemetryPlotPanel,
    )
    from .relay_autotune import RelayTuneAnalysis
    from .serial_client import SerialClient
else:
    from config import (
        BUFFER_MAX_SAMPLES, GAP_THRESHOLD_SEC,
        N_DEFAULT, N_MAX, N_MIN,
        PID_GAIN_MAX, PID_GAIN_MIN, POLL_INTERVAL_MS,
        RENDER_INTERVAL_MS, RPM_MIN, SETTINGS_PATH,
        TT_DEFAULT, TT_MAX, TT_MIN,
        TUNE_BUFFER_MAX, TUNE_MAX_RPM, TUNE_MAX_SECONDS, TUNE_MIN_RPM,
        clamp, compute_auto_anti_windup, compute_filter_tf_from_n,
        kb_to_tt, tt_to_kb,
    )
    from panels import (
        AntiWindupFilterPanel, AutoTunePanel, ConnectionBar,
        PidControlPanel, TelemetryPlotPanel,
    )
    from relay_autotune import RelayTuneAnalysis
    from serial_client import SerialClient


class Dashboard(QWidget):
    def __init__(self, simulator=False, settings_path=SETTINGS_PATH):
        super().__init__()
        self.simulator_mode = simulator
        self._settings_path = settings_path
        self.setWindowTitle("PID Motor DC - Dashboard")

        self.client = SerialClient()
        self.telemetry_seen = False
        self.connected_at = None

        # Fixed-capacity ring buffers decoupled from plot rendering
        self.t = deque(maxlen=BUFFER_MAX_SAMPLES)
        self.sp = deque(maxlen=BUFFER_MAX_SAMPLES)
        self.rpm = deque(maxlen=BUFFER_MAX_SAMPLES)
        self.t0 = None
        self._last_firmware_time_s = None
        self._time_offset = 0.0
        self._last_rel_t = None
        self._plot_dirty = False

        self.tuning = False
        self.tune_acknowledged = False
        self.tuning_started = None
        self.last_tuning_telemetry = None
        self.tuning_analysis = None
        self.tuning_t = deque(maxlen=TUNE_BUFFER_MAX)
        self.tuning_rpm = deque(maxlen=TUNE_BUFFER_MAX)
        self.tuning_result = None
        self.tuning_pwm = 80
        self._previous_pid_snapshot = None
        self._last_tune_duration = 0.0

        root = QVBoxLayout(self)
        self.connBar = ConnectionBar()
        self.pidPanel = PidControlPanel()
        self.awDfPanel = AntiWindupFilterPanel()
        self.tunePanel = AutoTunePanel()
        self.plotPanel = TelemetryPlotPanel()

        root.addWidget(self.connBar)

        self.tabs = QTabWidget()
        self.controlTab = QWidget()
        control_layout = QVBoxLayout(self.controlTab)
        control_layout.addWidget(self.pidPanel)
        control_layout.addWidget(self.tunePanel)
        control_layout.addWidget(self.plotPanel, 1)
        self.tabs.addTab(self.controlTab, "Kontrol PID")

        self.antiWindupTab = QWidget()
        anti_windup_layout = QVBoxLayout(self.antiWindupTab)
        anti_windup_layout.addWidget(self.awDfPanel)
        anti_windup_layout.addStretch(1)
        self.tabs.addTab(self.antiWindupTab, "Anti-Windup & Filter D")
        root.addWidget(self.tabs, 1)

        # Direct aliases preserved for compatibility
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
        self.btnUndoTune = self.tunePanel.btnUndoTune

        self.plot = self.plotPanel.plot
        self.cSp = self.plotPanel.cSp
        self.cRpm = self.plotPanel.cRpm
        self.cTune = self.plotPanel.cTune

        self._load_settings()
        self._recompute_aw_df(send_to_hw=False)

        # --- signals ---
        self.connBar.btnRefresh.clicked.connect(self.refreshPorts)
        self.btnConn.clicked.connect(self.toggleConnect)

        self.btnApply.clicked.connect(self.applyAll)
        self.btnStart.clicked.connect(self.start)
        self.btnStop.clicked.connect(self.stop)

        self.spControl.setpointSent.connect(self.sendSetpoint)
        self.kp.valueChanged.connect(lambda v: self._on_pid_gain_changed("KP", v))
        self.ki.valueChanged.connect(lambda v: self._on_pid_gain_changed("KI", v))
        self.kd.valueChanged.connect(lambda v: self._on_pid_gain_changed("KD", v))

        self.awDfPanel.awModeChanged.connect(self._on_aw_mode_changed)
        self.awDfPanel.awTtCommitted.connect(self._on_aw_tt_committed)
        self.awDfPanel.dfModeChanged.connect(self._on_df_mode_changed)
        self.awDfPanel.dfNCommitted.connect(self._on_df_n_committed)

        self.btnTune.clicked.connect(self.start_tuning)
        self.btnCancelTune.clicked.connect(self.cancel_tuning)
        self.btnApplyTune.clicked.connect(self.apply_tuning_result)
        self.btnDiscardTune.clicked.connect(self.discard_tuning_result)
        self.btnUndoTune.clicked.connect(self.undo_tuning_result)

        self.plotPanel.spWindowSec.valueChanged.connect(lambda _: self._mark_plot_dirty())
        self.plotPanel.cbYScale.currentIndexChanged.connect(lambda _: self._mark_plot_dirty())

        # Decoupled serial reception (50 Hz) and fixed-FPS plot rendering (~30 FPS)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(POLL_INTERVAL_MS)

        self.render_timer = QTimer(self)
        self.render_timer.timeout.connect(self._render_plot)
        self.render_timer.start(RENDER_INTERVAL_MS)

        self.refreshPorts()
        self._mark_plot_dirty()
        self._render_plot()

    # ---------- persistensi pengaturan AW & Filter D ----------
    def _load_settings(self):
        try:
            with open(self._settings_path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
        except Exception:
            return

        aw_mode = data.get("aw_mode", "auto")
        if aw_mode in ("auto", "manual"):
            self.awDfPanel.set_aw_mode_silent(aw_mode)
        if "aw_tt_manual" in data:
            try:
                self.awDfPanel.ttField.set_value_silent(
                    clamp(float(data["aw_tt_manual"]), TT_MIN, TT_MAX)
                )
            except (TypeError, ValueError):
                pass

        df_mode = data.get("df_mode", "auto")
        if df_mode in ("auto", "manual"):
            self.awDfPanel.set_df_mode_silent(df_mode)
        if "df_n_manual" in data:
            try:
                self.awDfPanel.nField.set_value_silent(
                    clamp(float(data["df_n_manual"]), N_MIN, N_MAX)
                )
            except (TypeError, ValueError):
                pass

    def _save_settings(self):
        payload = {
            "aw_mode": self.awDfPanel.aw_mode(),
            "aw_tt_manual": float(self.awDfPanel.ttField.value()),
            "df_mode": self.awDfPanel.df_mode(),
            "df_n_manual": float(self.awDfPanel.nField.value()),
        }
        try:
            with open(self._settings_path, "w", encoding="utf-8") as fh:
                json.dump(payload, fh, indent=2)
        except Exception:
            pass

    # ---------- Anti-Windup & Filter D ----------
    def _recompute_aw_df(self, send_to_hw=False, include_aw=True, include_df=True):
        kp = self.kp.value()
        ki = self.ki.value()
        kd = self.kd.value()
        cmds = []

        if include_aw:
            if self.awDfPanel.aw_mode() == "auto":
                tt, kb = compute_auto_anti_windup(kp, ki, kd)
            else:
                tt = float(self.awDfPanel.ttField.value())
                kb = tt_to_kb(tt)
            self.kb.blockSignals(True)
            self.kb.setValue(kb)
            self.kb.blockSignals(False)
            self.awDfPanel.update_aw_display(tt, kb)
            cmds.append(f"KB {kb:.4f}")

        if include_df:
            if self.awDfPanel.df_mode() == "auto":
                n_val = N_DEFAULT
            else:
                n_val = float(self.awDfPanel.nField.value())
            td, tf = compute_filter_tf_from_n(kp, kd, n_val)
            self.tf.blockSignals(True)
            self.tf.setValue(tf)
            self.tf.blockSignals(False)
            self.awDfPanel.update_df_display(n_val, tf, td)
            cmds.append(f"TF {tf:.4f}")

        if send_to_hw and cmds and self.client.is_connected and self.telemetry_seen and not self.tuning:
            cmds.append("CFG")
            self.send_batch(cmds)

    def _on_pid_gain_changed(self, prefix, value):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            # Keep displayed Auto calculations fresh even while offline
            self._recompute_aw_df(
                send_to_hw=False,
                include_aw=(self.awDfPanel.aw_mode() == "auto"),
                include_df=(self.awDfPanel.df_mode() == "auto"),
            )
            return

        cmds = [f"{prefix} {value:.4f}"]
        if self.awDfPanel.aw_mode() == "auto":
            tt, kb = compute_auto_anti_windup(self.kp.value(), self.ki.value(), self.kd.value())
            self.kb.blockSignals(True)
            self.kb.setValue(kb)
            self.kb.blockSignals(False)
            self.awDfPanel.update_aw_display(tt, kb)
            cmds.append(f"KB {kb:.4f}")
        if self.awDfPanel.df_mode() == "auto":
            td, tf = compute_filter_tf_from_n(self.kp.value(), self.kd.value(), N_DEFAULT)
            self.tf.blockSignals(True)
            self.tf.setValue(tf)
            self.tf.blockSignals(False)
            self.awDfPanel.update_df_display(N_DEFAULT, tf, td)
            cmds.append(f"TF {tf:.4f}")
        cmds.append("CFG")
        self.send_batch(cmds)

    def _on_aw_mode_changed(self, _mode):
        self._save_settings()
        self._recompute_aw_df(send_to_hw=True, include_aw=True, include_df=False)

    def _on_aw_tt_committed(self, _tt):
        self._save_settings()
        self._recompute_aw_df(send_to_hw=True, include_aw=True, include_df=False)

    def _on_df_mode_changed(self, _mode):
        self._save_settings()
        self._recompute_aw_df(send_to_hw=True, include_aw=False, include_df=True)

    def _on_df_n_committed(self, _n_val):
        self._save_settings()
        self._recompute_aw_df(send_to_hw=True, include_aw=False, include_df=True)

    # ---------- koneksi ----------
    def refreshPorts(self):
        self.cbPort.clear()
        for port in self.client.list_ports(self.simulator_mode):
            self.cbPort.addItem(port)

    def _append_gap_break(self):
        if not self.t:
            return
        last_t = self._last_rel_t if self._last_rel_t is not None else self.t[-1]
        if math.isfinite(last_t):
            self.t.append(last_t + 0.01)
            self.sp.append(float("nan"))
            self.rpm.append(float("nan"))
            self._time_offset = last_t + 0.5
            self._plot_dirty = True

    def toggleConnect(self):
        if self.client.is_connected:
            if self.tuning:
                self.send("STOP")
                self._set_tuning_state("Idle")
            self.client.disconnect()
            self.btnConn.setText("Connect")
            self.lblStatus.setText("Terputus")
            self.telemetry_seen = False
            self.connected_at = None
            self._append_gap_break()
            self.t0 = None
            self._last_firmware_time_s = None
            self.pidPanel.reset_indicators()
            self.awDfPanel.update_saturation(False)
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
            self.t0 = None
            self._last_firmware_time_s = None
            self.cTune.setData([], [])
            self.pidPanel.reset_indicators()
            self.awDfPanel.update_saturation(False)
            self.plotPanel.update_packet_stats(0, 0)
        except Exception as e:
            self.lblStatus.setText(f"Gagal: {e}")

    def closeEvent(self, event):
        self.timer.stop()
        self.render_timer.stop()
        if self.tuning:
            self.send("STOP")
        self.client.disconnect()
        event.accept()

    def _handle_serial_error(self, message):
        """Disconnect cleanly on fatal serial error so UI never freezes or spams tracebacks."""
        was_tuning = self.tuning
        self.client.disconnect()
        self.btnConn.setText("Connect")
        self.telemetry_seen = False
        self.connected_at = None
        self._append_gap_break()
        self.t0 = None
        self._last_firmware_time_s = None
        self.pidPanel.reset_indicators()
        self.awDfPanel.update_saturation(False)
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
        self.btnUndoTune.setEnabled(
            self._previous_pid_snapshot is not None and not self.tuning and connected_ready
        )

        waiting_for_board = self.client.is_connected and not self.telemetry_seen
        controls_enabled = not self.tuning and not waiting_for_board
        self.pidPanel.set_controls_enabled(controls_enabled)
        self.awDfPanel.set_controls_enabled(controls_enabled)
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

        # Save previous PID parameters for one-click Undo after auto-apply
        self._previous_pid_snapshot = {
            "kp": self.kp.value(),
            "ki": self.ki.value(),
            "kd": self.kd.value(),
            "kb": self.kb.value(),
            "tf": self.tf.value(),
            "sp": setpoint,
        }
        self.tuning_pwm = self.tunePwm.value()
        self.tuning_analysis = RelayTuneAnalysis(setpoint, self.tuning_pwm)
        self.tuning_t.clear()
        self.tuning_rpm.clear()
        self.tuning_result = None
        self._last_tune_duration = 0.0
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
        self._previous_pid_snapshot = None
        self._set_tuning_state("Idle", "dibatalkan (parameter lama tetap aktif)")
        self.lblTuneResult.setText("Auto-tuning dibatalkan; parameter PID lama tetap dipakai.")
        self.cTune.setData([], [])
        self._mark_plot_dirty()

    def _finish_tuning_failed(self, reason):
        self.send("TUNE STOP")
        self._previous_pid_snapshot = None
        self._set_tuning_state("Failed", reason)
        self.lblTuneResult.setText(f"Tuning gagal: {reason}. Parameter PID lama tetap dipakai.")
        self.cTune.setData([], [])
        self._mark_plot_dirty()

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
        self._plot_dirty = True

        result = self.tuning_analysis.add_sample(timestamp, rpm)
        if result is None:
            return
        if any(
            not math.isfinite(result[key]) or result[key] < PID_GAIN_MIN or result[key] > PID_GAIN_MAX
            for key in ("kp", "ki", "kd")
        ):
            self._finish_tuning_failed(
                f"gain hasil di luar rentang aman (0..{int(PID_GAIN_MAX)})"
            )
            return

        self.tuning_result = result
        self._last_tune_duration = elapsed

        # Stop relay feedback first, then apply directly into active PID mode
        self.send("TUNE STOP")
        if not self.client.is_connected:
            self.tuning_result = None
            self._set_tuning_state("Failed", "gagal menghentikan relay")
            self.lblTuneResult.setText(
                "Tuning gagal: relay tidak dapat dihentikan; parameter lama tetap dipakai."
            )
            return

        self.lblTuneResult.setText(
            f"Ku={result['ku']:.4f} PWM/RPM | Pu={result['pu']:.3f} s | "
            f"Kp={result['kp']:.3f} | Ki={result['ki']:.3f} | "
            f"Kd={result['kd']:.3f} | Waktu={self._last_tune_duration:.1f} s | Berhasil"
        )
        self.apply_tuning_result()

    def _handle_firmware_status(self, line):
        parts = line.split(",")
        if parts == ["A", "TUNING"] and self.tuning:
            self.tune_acknowledged = True
            return
        if len(parts) == 3 and parts[0] == "F" and parts[1] == "TUNE":
            if self.tuning:
                self._previous_pid_snapshot = None
                self._set_tuning_state("Failed", parts[2].lower())
                self.lblTuneResult.setText(
                    f"Tuning gagal: {parts[2].lower()}. Parameter PID lama tetap dipakai."
                )
                self.cTune.setData([], [])
                self._mark_plot_dirty()
            return
        if len(parts) == 6 and parts[0] == "C":
            try:
                _kp = float(parts[1])
                _ki = float(parts[2])
                _kd = float(parts[3])
                kb_fw = float(parts[4])
                tf_fw = float(parts[5])
            except ValueError:
                return
            self.awDfPanel.update_firmware_values(kb_fw, tf_fw)
            self.kb.blockSignals(True)
            self.kb.setValue(kb_fw)
            self.kb.blockSignals(False)
            self.tf.blockSignals(True)
            self.tf.setValue(tf_fw)
            self.tf.blockSignals(False)
            self.awDfPanel.update_aw_display(kb_to_tt(kb_fw), kb_fw)
            n_cur = N_DEFAULT if self.awDfPanel.df_mode() == "auto" else self.awDfPanel.nField.value()
            self.awDfPanel.update_df_display(n_cur, tf_fw)

    # ---------- aksi PID ----------
    def _pid_commands(self, include_sp=True, reset_state=False, include_mode1=False):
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
        if include_mode1:
            cmds.append("MODE 1")
        cmds.append("CFG")
        return cmds

    def applyAll(self, *_):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        self._recompute_aw_df(
            send_to_hw=False,
            include_aw=(self.awDfPanel.aw_mode() == "auto"),
            include_df=(self.awDfPanel.df_mode() == "auto"),
        )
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
            (self.kp, clamp(result["kp"], PID_GAIN_MIN, PID_GAIN_MAX)),
            (self.ki, clamp(result["ki"], PID_GAIN_MIN, PID_GAIN_MAX)),
            (self.kd, clamp(result["kd"], PID_GAIN_MIN, PID_GAIN_MAX)),
        ):
            widget.blockSignals(True)
            widget.setValue(value)
            widget.blockSignals(False)

        # Recalculate Auto AW/D-filter from new gains; keep Manual values unchanged
        self._recompute_aw_df(
            send_to_hw=False,
            include_aw=(self.awDfPanel.aw_mode() == "auto"),
            include_df=(self.awDfPanel.df_mode() == "auto"),
        )
        self.tuning = False
        self.send_batch(
            self._pid_commands(include_sp=True, reset_state=True, include_mode1=True)
        )
        if "Diterapkan otomatis" not in self.lblTuneResult.text():
            self.lblTuneResult.setText(self.lblTuneResult.text() + " | Diterapkan otomatis")
        self.tuning_result = None
        self._set_tuning_state("Completed")

    def undo_tuning_result(self):
        if not self._previous_pid_snapshot or self.tuning:
            return
        if not self.client.is_connected or not self.telemetry_seen:
            return
        snap = self._previous_pid_snapshot
        for widget, key in ((self.kp, "kp"), (self.ki, "ki"), (self.kd, "kd")):
            widget.blockSignals(True)
            widget.setValue(clamp(snap[key], PID_GAIN_MIN, PID_GAIN_MAX))
            widget.blockSignals(False)

        self._recompute_aw_df(
            send_to_hw=False,
            include_aw=(self.awDfPanel.aw_mode() == "auto"),
            include_df=(self.awDfPanel.df_mode() == "auto"),
        )
        self.send_batch(
            self._pid_commands(include_sp=True, reset_state=True, include_mode1=True)
        )
        self._previous_pid_snapshot = None
        self.lblTuneResult.setText("Parameter PID sebelumnya dikembalikan.")
        self._set_tuning_state("Idle", "parameter sebelumnya dikembalikan")

    def discard_tuning_result(self):
        self.tuning_result = None
        self._set_tuning_state("Idle", "hasil dibuang")
        self.lblTuneResult.setText("Hasil tuning dibuang; parameter PID tidak berubah.")
        self.cTune.setData([], [])
        self._mark_plot_dirty()

    def start(self):
        if self.tuning or not self.client.is_connected or not self.telemetry_seen:
            return
        self._recompute_aw_df(
            send_to_hw=False,
            include_aw=(self.awDfPanel.aw_mode() == "auto"),
            include_df=(self.awDfPanel.df_mode() == "auto"),
        )
        self.send_batch(self._pid_commands(include_sp=True, include_mode1=True))

    def stop(self):
        was_tuning = self.tuning
        self.send("STOP")
        if was_tuning and self.client.is_connected:
            self._previous_pid_snapshot = None
            self._set_tuning_state("Idle", "dihentikan")
            self.cTune.setData([], [])
            self._mark_plot_dirty()
        self.spControl.set_value_silent(RPM_MIN)

    # ---------- baca telemetri & render terpisah ----------
    def _mark_plot_dirty(self):
        self._plot_dirty = True

    def _render_plot(self):
        if not self._plot_dirty:
            return
        self._plot_dirty = False
        if not self.t:
            window_s = float(self.plotPanel.spWindowSec.value())
            zero_line = [0.0, 0.0]
            self.plotPanel.render_series(
                [0.0, window_s],
                zero_line,
                zero_line,
                list(self.tuning_t),
                list(self.tuning_rpm),
            )
            return

        self.plotPanel.render_series(
            list(self.t),
            list(self.sp),
            list(self.rpm),
            list(self.tuning_t),
            list(self.tuning_rpm),
        )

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
            if (
                self._last_firmware_time_s is not None
                and sample.time_s < self._last_firmware_time_s
            ):
                self._append_gap_break()
                self.t0 = sample.time_s
                self._last_rel_t = None

            if self.t0 is None:
                self.t0 = sample.time_s
            self._last_firmware_time_s = sample.time_s
            rel_t = self._time_offset + (sample.time_s - self.t0)

            # Break plot line with NaN when a time gap occurs instead of drawing a false line
            if self._last_rel_t is not None and (rel_t - self._last_rel_t) > GAP_THRESHOLD_SEC:
                self.t.append((self._last_rel_t + rel_t) * 0.5)
                self.sp.append(float("nan"))
                self.rpm.append(float("nan"))

            self.t.append(rel_t)
            self.sp.append(sample.setpoint)
            self.rpm.append(sample.rpm)
            self._last_rel_t = rel_t

            if not self.telemetry_seen:
                first_telemetry = True
            self.telemetry_seen = True
            last_sample = sample
            self._handle_tuning_sample(rel_t, sample.rpm)

        self.plotPanel.update_packet_stats(
            self.client.dropped_packets, self.client.corrupt_lines
        )

        if first_telemetry and not self.tuning:
            self._set_tuning_state("Idle")
            self.send("CFG")

        if last_sample is not None:
            self._plot_dirty = True
            self.pidPanel.update_indicators(last_sample.rpm, last_sample.pwm, last_sample.saturated)
            self.awDfPanel.update_saturation(last_sample.saturated)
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
    window.resize(980, 760)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
