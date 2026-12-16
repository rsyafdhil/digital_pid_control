"""Modular UI panels for the unified PID Motor DC dashboard."""

import math
import time

import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QButtonGroup, QComboBox, QDoubleSpinBox, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPushButton,
    QRadioButton, QSlider, QSpinBox, QVBoxLayout, QWidget
)

if __package__:
    from .config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        MAX_PLOT_POINTS, N_DEFAULT, N_MAX, N_MIN,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN, SP_SYNC_GRACE_SEC, SP_THROTTLE_MS,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TT_DEFAULT, TT_MAX, TT_MIN,
        TUNE_DEFAULT_PWM, TUNE_MAX_PWM, TUNE_MIN_PWM,
        WINDOW_SECONDS_DEFAULT, WINDOW_SECONDS_MAX, WINDOW_SECONDS_MIN,
        clamp,
    )
else:
    from config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        MAX_PLOT_POINTS, N_DEFAULT, N_MAX, N_MIN,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN, SP_SYNC_GRACE_SEC, SP_THROTTLE_MS,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TT_DEFAULT, TT_MAX, TT_MIN,
        TUNE_DEFAULT_PWM, TUNE_MAX_PWM, TUNE_MIN_PWM,
        WINDOW_SECONDS_DEFAULT, WINDOW_SECONDS_MAX, WINDOW_SECONDS_MIN,
        clamp,
    )


class _NumericLineEdit(QLineEdit):
    """QLineEdit that emits focusLost when blurred."""
    focusLost = Signal()

    def focusOutEvent(self, event):
        super().focusOutEvent(event)
        self.focusLost.emit()


class _BoundedNumericField(QWidget):
    """Reusable bounded numeric QLineEdit with Enter/blur commit, clamping, and visual cue."""

    valueCommitted = Signal(float)

    def __init__(
        self,
        min_val,
        max_val,
        initial_val,
        as_int=False,
        decimals=3,
        unit="",
        width=74,
        parent=None,
    ):
        super().__init__(parent)
        self.min_val = float(min_val)
        self.max_val = float(max_val)
        self.as_int = as_int
        self.decimals = decimals
        self.unit = unit
        self._last_valid = self._format_num(clamp(initial_val, self.min_val, self.max_val))
        self._dirty = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)

        row = QHBoxLayout()
        row.setContentsMargins(0, 0, 0, 0)
        self.edit = _NumericLineEdit(self._format_text(self._last_valid))
        self.edit.setFixedWidth(width)
        self.edit.setAlignment(Qt.AlignRight)
        row.addWidget(self.edit)
        if unit:
            row.addWidget(QLabel(unit))
        layout.addLayout(row)

        self.lblFeedback = QLabel("")
        self.lblFeedback.setStyleSheet("color:#b35c00;font-size:11px;")
        self.lblFeedback.setVisible(False)
        layout.addWidget(self.lblFeedback)

        self._feedback_timer = QTimer(self)
        self._feedback_timer.setSingleShot(True)
        self._feedback_timer.timeout.connect(self._clear_feedback)

        self.edit.textEdited.connect(self._on_edited)
        self.edit.returnPressed.connect(self._commit)
        self.edit.focusLost.connect(self._commit)

    def _format_num(self, val):
        return int(round(val)) if self.as_int else float(val)

    def _format_text(self, val):
        if self.as_int:
            return str(int(round(val)))
        return f"{float(val):.{self.decimals}f}".rstrip("0").rstrip(".") or "0"

    def value(self):
        return self._last_valid

    def set_enabled(self, enabled):
        self.edit.setEnabled(enabled)

    def set_value_silent(self, val):
        clamped = self._format_num(clamp(val, self.min_val, self.max_val))
        self._last_valid = clamped
        self._dirty = False
        self.edit.blockSignals(True)
        self.edit.setText(self._format_text(clamped))
        self.edit.blockSignals(False)

    def _on_edited(self, _text):
        self._dirty = True

    def _commit(self):
        expected = self._format_text(self._last_valid)
        if not self._dirty and self.edit.text().strip() == expected:
            return
        raw = self.edit.text().strip()
        self._dirty = False
        try:
            parsed = float(raw)
        except ValueError:
            self._revert_invalid("Input harus angka; dikembalikan ke nilai terakhir.")
            return
        if not math.isfinite(parsed):
            self._revert_invalid("Input tidak valid; dikembalikan ke nilai terakhir.")
            return

        candidate = int(round(parsed)) if self.as_int else parsed
        clamped = self._format_num(clamp(candidate, self.min_val, self.max_val))
        if (self.as_int and candidate != clamped) or (not self.as_int and abs(candidate - clamped) > 1e-9):
            lo_txt = self._format_text(self.min_val)
            hi_txt = self._format_text(self.max_val)
            val_txt = self._format_text(clamped)
            suffix = f" {self.unit}" if self.unit else ""
            self._show_feedback(
                f"Nilai {raw} di luar batas ({lo_txt}..{hi_txt}), dikoreksi ke {val_txt}{suffix}.",
                is_error=False,
            )

        self.set_value_silent(clamped)
        self.valueCommitted.emit(float(clamped))

    def _revert_invalid(self, message):
        self.edit.blockSignals(True)
        self.edit.setText(self._format_text(self._last_valid))
        self.edit.blockSignals(False)
        self._show_feedback(message, is_error=True)

    def _show_feedback(self, message, is_error=False):
        if is_error:
            self.edit.setStyleSheet("border:1px solid #c0392b;background:#fdecea;")
            self.lblFeedback.setStyleSheet("color:#c0392b;font-size:11px;font-weight:bold;")
        else:
            self.edit.setStyleSheet("border:1px solid #e67e22;background:#fef5e7;")
            self.lblFeedback.setStyleSheet("color:#b35c00;font-size:11px;font-weight:bold;")
        self.lblFeedback.setText(message)
        self.lblFeedback.setVisible(True)
        self._feedback_timer.start(2200)

    def _clear_feedback(self):
        self.edit.setStyleSheet("")
        self.lblFeedback.setVisible(False)
        self.lblFeedback.setText("")


class SetpointControl(QWidget):
    """Synchronized live RPM slider + bounded numeric input with throttling."""

    setpointSent = Signal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._last_valid_sp = RPM_MIN
        self._last_sent_time = 0.0
        self._last_sent_value = None
        self._pending_sp = None
        self._last_user_send_monotonic = 0.0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)

        row = QHBoxLayout()
        self.lblTitle = QLabel(f"Setpoint RPM ({RPM_MIN}..{RPM_MAX}):")
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(RPM_MIN, RPM_MAX)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(25)
        self.slider.setTracking(True)  # live updates while dragging (like HTML input event)
        self.slider.setValue(RPM_MIN)

        self._field = _BoundedNumericField(
            RPM_MIN, RPM_MAX, RPM_MIN, as_int=True, unit="RPM", width=72
        )
        # Preserve spInput and lblFeedback attributes for external callers and tests
        self.spInput = self._field.edit
        self.lblFeedback = self._field.lblFeedback
        self.spInput.setToolTip(f"Masukkan RPM antara {RPM_MIN} dan {RPM_MAX}, lalu tekan Enter")

        row.addWidget(self.lblTitle)
        row.addWidget(self.slider, 1)
        row.addWidget(self._field)
        layout.addLayout(row)

        self._throttle_timer = QTimer(self)
        self._throttle_timer.setSingleShot(True)
        self._throttle_timer.timeout.connect(self._flush_pending_slider)

        self.slider.valueChanged.connect(self._on_slider_input)
        self.slider.sliderReleased.connect(self._on_slider_released)
        self._field.valueCommitted.connect(self._on_field_committed)

    @property
    def _text_dirty(self):
        return self._field._dirty

    @_text_dirty.setter
    def _text_dirty(self, value):
        self._field._dirty = bool(value)

    def value(self):
        return self._last_valid_sp

    def set_enabled(self, enabled):
        self.slider.setEnabled(enabled)
        self._field.set_enabled(enabled)

    def set_value_silent(self, val):
        """Programmatically set slider and numeric box without emitting setpointSent."""
        clamped = int(round(clamp(val, RPM_MIN, RPM_MAX)))
        self._throttle_timer.stop()
        self._pending_sp = None
        self._last_valid_sp = clamped

        self.slider.blockSignals(True)
        self.slider.setValue(clamped)
        self.slider.blockSignals(False)
        self._field.set_value_silent(clamped)

    def sync_from_hardware(self, hw_sp):
        """Sync UI with controller's actual setpoint unless user is actively editing."""
        if self.slider.isSliderDown() or self.spInput.hasFocus():
            return
        if time.monotonic() - self._last_user_send_monotonic < SP_SYNC_GRACE_SEC:
            return
        clamped = int(round(clamp(hw_sp, RPM_MIN, RPM_MAX)))
        if clamped != self._last_valid_sp or self.spInput.text() != str(clamped):
            self.set_value_silent(clamped)

    def _on_slider_input(self, val):
        clamped = int(clamp(val, RPM_MIN, RPM_MAX))
        self._last_valid_sp = clamped
        self._field.set_value_silent(clamped)
        self._schedule_throttled_send(clamped)

    def _on_slider_released(self):
        self._throttle_timer.stop()
        val = int(clamp(self.slider.value(), RPM_MIN, RPM_MAX))
        self._pending_sp = None
        self._emit_setpoint(val)

    def _on_field_committed(self, val):
        clamped = int(round(clamp(val, RPM_MIN, RPM_MAX)))
        self.set_value_silent(clamped)
        self._emit_setpoint(clamped)

    def _schedule_throttled_send(self, val):
        now = time.monotonic()
        elapsed_ms = (now - self._last_sent_time) * 1000.0
        if elapsed_ms >= SP_THROTTLE_MS:
            self._throttle_timer.stop()
            self._pending_sp = None
            self._emit_setpoint(val)
        else:
            self._pending_sp = val
            remaining_ms = max(1, int(SP_THROTTLE_MS - elapsed_ms))
            if not self._throttle_timer.isActive():
                self._throttle_timer.start(remaining_ms)

    def _flush_pending_slider(self):
        if self._pending_sp is not None:
            val = self._pending_sp
            self._pending_sp = None
            self._emit_setpoint(val)

    def _emit_setpoint(self, val):
        now = time.monotonic()
        self._last_sent_time = now
        self._last_user_send_monotonic = now
        self._last_sent_value = val
        self.setpointSent.emit(val)


class ConnectionBar(QWidget):
    """Single hardware/simulator connection bar."""

    def __init__(self, parent=None):
        super().__init__(parent)
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)

        self.cbPort = QComboBox()
        self.btnRefresh = QPushButton("Refresh")
        self.btnConn = QPushButton("Connect")
        self.lblStatus = QLabel("Belum terhubung")

        row.addWidget(QLabel("Port:"))
        row.addWidget(self.cbPort)
        row.addWidget(self.btnRefresh)
        row.addWidget(self.btnConn)
        row.addWidget(self.lblStatus, 1)


class PidControlPanel(QGroupBox):
    """PID gains, live RPM slider, action buttons, and RPM/PWM/Saturation indicators."""

    def __init__(self, parent=None):
        super().__init__("Kontrol PID & Setpoint", parent)
        layout = QVBoxLayout(self)

        # --- PID parameters ---
        grid = QGridLayout()
        self.kp = QDoubleSpinBox()
        self.kp.setDecimals(3)
        self.kp.setRange(PID_GAIN_MIN, PID_GAIN_MAX)
        self.kp.setSingleStep(0.1)
        self.kp.setValue(KP_DEFAULT)

        self.ki = QDoubleSpinBox()
        self.ki.setDecimals(3)
        self.ki.setRange(PID_GAIN_MIN, PID_GAIN_MAX)
        self.ki.setSingleStep(0.1)
        self.ki.setValue(KI_DEFAULT)

        self.kd = QDoubleSpinBox()
        self.kd.setDecimals(3)
        self.kd.setRange(PID_GAIN_MIN, PID_GAIN_MAX)
        self.kd.setSingleStep(0.01)
        self.kd.setValue(KD_DEFAULT)

        # Kept for Dashboard alias compatibility; visually managed in AntiWindupFilterPanel
        self.kb = QDoubleSpinBox()
        self.kb.setDecimals(3)
        self.kb.setRange(KB_MIN, KB_MAX)
        self.kb.setValue(KB_DEFAULT)
        self.kb.setVisible(False)

        self.tf = QDoubleSpinBox()
        self.tf.setDecimals(4)
        self.tf.setRange(TF_MIN, TF_MAX)
        self.tf.setValue(TF_DEFAULT)
        self.tf.setVisible(False)

        for i, (name, widget) in enumerate([("Kp", self.kp), ("Ki", self.ki), ("Kd", self.kd)]):
            widget.setKeyboardTracking(False)
            grid.addWidget(QLabel(name), 0, i)
            grid.addWidget(widget, 1, i)
        layout.addLayout(grid)

        # --- Live Setpoint RPM Slider + Numeric Input ---
        self.spControl = SetpointControl()
        layout.addWidget(self.spControl)

        # --- Action buttons ---
        btnRow = QHBoxLayout()
        self.btnApply = QPushButton("Apply PID + SP")
        self.btnStart = QPushButton("START (mode PID)")
        self.btnStop = QPushButton("STOP")
        self.btnStop.setStyleSheet("background:#c0392b;color:white;font-weight:bold;")
        btnRow.addWidget(self.btnApply)
        btnRow.addWidget(self.btnStart)
        btnRow.addWidget(self.btnStop)
        layout.addLayout(btnRow)

        # --- Live Telemetry Indicators (RPM, PWM, Saturation) ---
        statusRow = QHBoxLayout()
        self.lblRpm = QLabel("RPM: -")
        self.lblRpm.setStyleSheet("font-size:28px;font-weight:bold;")
        self.lblPwm = QLabel("PWM: 0 (0%)")
        self.lblPwm.setStyleSheet("font-size:14px;font-weight:bold;")
        self.lblSaturated = QLabel("Normal")
        self.lblSaturated.setStyleSheet("padding:3px 8px;border-radius:3px;color:#555;")
        statusRow.addWidget(self.lblRpm, 1)
        statusRow.addWidget(self.lblPwm)
        statusRow.addWidget(self.lblSaturated)
        layout.addLayout(statusRow)

    def set_controls_enabled(self, enabled):
        for w in (self.kp, self.ki, self.kd, self.btnApply, self.btnStart):
            w.setEnabled(enabled)
        self.spControl.set_enabled(enabled)

    def update_indicators(self, rpm, pwm, saturated):
        self.lblRpm.setText(f"RPM: {rpm:.0f}")
        pct = abs(pwm) * 100.0 / PWM_MAX
        self.lblPwm.setText(f"PWM: {pwm} ({pct:.0f}%)")
        if saturated:
            self.lblSaturated.setText("SATURATED")
            self.lblSaturated.setStyleSheet(
                "background:#e67e22;color:white;font-weight:bold;padding:3px 8px;border-radius:3px;"
            )
        else:
            self.lblSaturated.setText("Normal")
            self.lblSaturated.setStyleSheet("padding:3px 8px;border-radius:3px;color:#555;")

    def reset_indicators(self):
        self.lblRpm.setText("RPM: -")
        self.lblPwm.setText("PWM: 0 (0%)")
        self.lblSaturated.setText("Normal")
        self.lblSaturated.setStyleSheet("padding:3px 8px;border-radius:3px;color:#555;")


class AntiWindupFilterPanel(QGroupBox):
    """Dedicated panel for independent Auto/Manual Anti-Windup and Derivative Filter settings."""

    awModeChanged = Signal(str)     # "auto" | "manual"
    awTtCommitted = Signal(float)   # manual Tt in seconds
    dfModeChanged = Signal(str)     # "auto" | "manual"
    dfNCommitted = Signal(float)    # manual N constant

    def __init__(self, parent=None):
        super().__init__("Pengaturan Anti-Windup & Filter D (Terpisah dari Auto-Tuning)", parent)
        root = QHBoxLayout(self)

        # --- Group 1: Anti-Windup (Back Calculation: Tt & Kb = 1/Tt) ---
        awBox = QGroupBox("Anti-Windup (Back Calculation)")
        awLayout = QVBoxLayout(awBox)

        awModeRow = QHBoxLayout()
        self.rbAwAuto = QRadioButton("Auto")
        self.rbAwManual = QRadioButton("Manual")
        self.rbAwAuto.setChecked(True)
        self._awGroup = QButtonGroup(self)
        self._awGroup.addButton(self.rbAwAuto)
        self._awGroup.addButton(self.rbAwManual)
        self.lblAwMode = QLabel("Mode: Auto")
        self.lblAwMode.setStyleSheet("font-weight:bold;color:#1f618d;")
        self.lblAwSat = QLabel("Normal")
        self.lblAwSat.setStyleSheet("padding:2px 6px;border-radius:3px;color:#555;")
        awModeRow.addWidget(self.rbAwAuto)
        awModeRow.addWidget(self.rbAwManual)
        awModeRow.addWidget(self.lblAwMode, 1)
        awModeRow.addWidget(self.lblAwSat)
        awLayout.addLayout(awModeRow)

        awInputRow = QHBoxLayout()
        awInputRow.addWidget(QLabel(f"Tt Manual ({TT_MIN}..{TT_MAX}):"))
        self.ttField = _BoundedNumericField(
            TT_MIN, TT_MAX, TT_DEFAULT, as_int=False, decimals=3, unit="s", width=74
        )
        self.ttInput = self.ttField.edit
        self.ttField.set_enabled(False)
        awInputRow.addWidget(self.ttField, 1)
        awLayout.addLayout(awInputRow)

        self.lblAwComputed = QLabel(f"Aktif: Tt = {TT_DEFAULT:.3f} s | Kb = {KB_DEFAULT:.3f} 1/s")
        self.lblAwFirmware = QLabel("Firmware: menunggu sinkron...")
        self.lblAwFirmware.setStyleSheet("color:#555;font-size:11px;")
        awLayout.addWidget(self.lblAwComputed)
        awLayout.addWidget(self.lblAwFirmware)

        # --- Group 2: Derivative Filter (First-Order LPF: Tf = Td / N) ---
        dfBox = QGroupBox("Filter D (Low-Pass Orde-1)")
        dfLayout = QVBoxLayout(dfBox)

        dfModeRow = QHBoxLayout()
        self.rbDfAuto = QRadioButton("Auto")
        self.rbDfManual = QRadioButton("Manual")
        self.rbDfAuto.setChecked(True)
        self._dfGroup = QButtonGroup(self)
        self._dfGroup.addButton(self.rbDfAuto)
        self._dfGroup.addButton(self.rbDfManual)
        self.lblDfMode = QLabel("Mode: Auto")
        self.lblDfMode.setStyleSheet("font-weight:bold;color:#1f618d;")
        dfModeRow.addWidget(self.rbDfAuto)
        dfModeRow.addWidget(self.rbDfManual)
        dfModeRow.addWidget(self.lblDfMode, 1)
        dfLayout.addLayout(dfModeRow)

        dfInputRow = QHBoxLayout()
        dfInputRow.addWidget(QLabel(f"Konstanta N ({int(N_MIN)}..{int(N_MAX)}):"))
        self.nField = _BoundedNumericField(
            N_MIN, N_MAX, N_DEFAULT, as_int=False, decimals=2, unit="", width=74
        )
        self.nInput = self.nField.edit
        self.nField.set_enabled(False)
        dfInputRow.addWidget(self.nField, 1)
        dfLayout.addLayout(dfInputRow)

        self.lblDfComputed = QLabel(f"Aktif: N = {N_DEFAULT:.1f} | Tf = {TF_DEFAULT:.3f} s")
        self.lblDfFirmware = QLabel("Firmware: menunggu sinkron...")
        self.lblDfFirmware.setStyleSheet("color:#555;font-size:11px;")
        dfLayout.addWidget(self.lblDfComputed)
        dfLayout.addWidget(self.lblDfFirmware)

        root.addWidget(awBox, 1)
        root.addWidget(dfBox, 1)

        self.rbAwAuto.toggled.connect(self._on_aw_mode_toggled)
        self.ttField.valueCommitted.connect(self.awTtCommitted.emit)
        self.rbDfAuto.toggled.connect(self._on_df_mode_toggled)
        self.nField.valueCommitted.connect(self.dfNCommitted.emit)

    def aw_mode(self):
        return "auto" if self.rbAwAuto.isChecked() else "manual"

    def df_mode(self):
        return "auto" if self.rbDfAuto.isChecked() else "manual"

    def set_aw_mode_silent(self, mode):
        is_auto = mode == "auto"
        self.rbAwAuto.blockSignals(True)
        self.rbAwManual.blockSignals(True)
        self.rbAwAuto.setChecked(is_auto)
        self.rbAwManual.setChecked(not is_auto)
        self.rbAwAuto.blockSignals(False)
        self.rbAwManual.blockSignals(False)
        self._apply_aw_mode_ui(is_auto)

    def set_df_mode_silent(self, mode):
        is_auto = mode == "auto"
        self.rbDfAuto.blockSignals(True)
        self.rbDfManual.blockSignals(True)
        self.rbDfAuto.setChecked(is_auto)
        self.rbDfManual.setChecked(not is_auto)
        self.rbDfAuto.blockSignals(False)
        self.rbDfManual.blockSignals(False)
        self._apply_df_mode_ui(is_auto)

    def _apply_aw_mode_ui(self, is_auto):
        self.lblAwMode.setText("Mode: Auto" if is_auto else "Mode: Manual")
        self.lblAwMode.setStyleSheet(
            "font-weight:bold;color:#1f618d;" if is_auto else "font-weight:bold;color:#8e44ad;"
        )
        self.ttField.set_enabled(not is_auto and self.isEnabled())

    def _apply_df_mode_ui(self, is_auto):
        self.lblDfMode.setText("Mode: Auto" if is_auto else "Mode: Manual")
        self.lblDfMode.setStyleSheet(
            "font-weight:bold;color:#1f618d;" if is_auto else "font-weight:bold;color:#8e44ad;"
        )
        self.nField.set_enabled(not is_auto and self.isEnabled())

    def _on_aw_mode_toggled(self, checked):
        self._apply_aw_mode_ui(checked)
        self.awModeChanged.emit("auto" if checked else "manual")

    def _on_df_mode_toggled(self, checked):
        self._apply_df_mode_ui(checked)
        self.dfModeChanged.emit("auto" if checked else "manual")

    def set_controls_enabled(self, enabled):
        self.rbAwAuto.setEnabled(enabled)
        self.rbAwManual.setEnabled(enabled)
        self.rbDfAuto.setEnabled(enabled)
        self.rbDfManual.setEnabled(enabled)
        self.ttField.set_enabled(enabled and self.rbAwManual.isChecked())
        self.nField.set_enabled(enabled and self.rbDfManual.isChecked())

    def update_aw_display(self, tt, kb):
        self.lblAwComputed.setText(f"Aktif: Tt = {tt:.3f} s | Kb = {kb:.3f} 1/s")

    def update_df_display(self, n_val, tf_val, td_val=None):
        if td_val is not None and td_val <= 0.0:
            self.lblDfComputed.setText(f"Aktif: N = {n_val:.1f} | Tf = {tf_val:.3f} s (Kd=0, fallback aman)")
        else:
            self.lblDfComputed.setText(f"Aktif: N = {n_val:.1f} | Tf = {tf_val:.3f} s")

    def update_firmware_values(self, kb_fw, tf_fw):
        tt_fw = (1.0 / kb_fw) if kb_fw > 0.0 else float("inf")
        tt_txt = f"{tt_fw:.3f} s" if math.isfinite(tt_fw) else "inf"
        self.lblAwFirmware.setText(f"Firmware aktual: Kb = {kb_fw:.3f} 1/s (Tt = {tt_txt})")
        self.lblDfFirmware.setText(f"Firmware aktual: Tf = {tf_fw:.4f} s")

    def update_saturation(self, saturated):
        if saturated:
            self.lblAwSat.setText("SATURATED")
            self.lblAwSat.setStyleSheet(
                "background:#e67e22;color:white;font-weight:bold;padding:2px 6px;border-radius:3px;"
            )
        else:
            self.lblAwSat.setText("Normal")
            self.lblAwSat.setStyleSheet("padding:2px 6px;border-radius:3px;color:#555;")


class AutoTunePanel(QGroupBox):
    """Relay feedback Ziegler-Nichols Auto-Tuning panel with automatic apply & undo."""

    def __init__(self, parent=None):
        super().__init__("Auto-Tuning (Ziegler-Nichols Relay Feedback)", parent)
        layout = QVBoxLayout(self)

        tuneRow = QHBoxLayout()
        self.tunePwm = QSpinBox()
        self.tunePwm.setRange(TUNE_MIN_PWM, TUNE_MAX_PWM)
        self.tunePwm.setValue(TUNE_DEFAULT_PWM)
        self.btnTune = QPushButton("AUTO TUNING")
        self.btnCancelTune = QPushButton("Cancel Tuning")
        self.btnCancelTune.setEnabled(False)
        self.btnTune.setEnabled(False)
        self.lblTuneStatus = QLabel("Idle")

        tuneRow.addWidget(self.btnTune)
        tuneRow.addWidget(self.btnCancelTune)
        tuneRow.addWidget(QLabel(f"Relay high PWM ({TUNE_MIN_PWM}..{TUNE_MAX_PWM}):"))
        tuneRow.addWidget(self.tunePwm)
        tuneRow.addWidget(QLabel("Tuning:"))
        tuneRow.addWidget(self.lblTuneStatus, 1)
        layout.addLayout(tuneRow)

        resultRow = QHBoxLayout()
        self.lblTuneResult = QLabel("Belum ada hasil tuning")

        # Kept hidden for backward-compatible attributes; auto-apply replaces manual confirmation
        self.btnApplyTune = QPushButton("Apply Parameters")
        self.btnDiscardTune = QPushButton("Discard")
        self.btnApplyTune.setEnabled(False)
        self.btnDiscardTune.setEnabled(False)
        self.btnApplyTune.setVisible(False)
        self.btnDiscardTune.setVisible(False)

        self.btnUndoTune = QPushButton("Kembalikan parameter sebelumnya")
        self.btnUndoTune.setEnabled(False)

        resultRow.addWidget(self.lblTuneResult, 1)
        resultRow.addWidget(self.btnApplyTune)
        resultRow.addWidget(self.btnDiscardTune)
        resultRow.addWidget(self.btnUndoTune)
        layout.addLayout(resultRow)


def _downsample_minmax(xs, ys, max_points=MAX_PLOT_POINTS):
    """Downsample series for display only while preserving peaks and NaN gaps."""
    n = len(xs)
    if n <= max_points or max_points < 4:
        return xs, ys

    buckets = max(1, max_points // 2)
    step = n / buckets
    out_x = []
    out_y = []
    for idx in range(buckets):
        start = int(idx * step)
        end = min(n, int((idx + 1) * step))
        if start >= end:
            continue
        seg_x = xs[start:end]
        seg_y = ys[start:end]
        # Preserve NaN breaks directly
        if any(math.isnan(v) for v in seg_y):
            for x_val, y_val in zip(seg_x, seg_y):
                out_x.append(x_val)
                out_y.append(y_val)
            continue
        min_i = min(range(len(seg_y)), key=seg_y.__getitem__)
        max_i = max(range(len(seg_y)), key=seg_y.__getitem__)
        if min_i == max_i:
            out_x.append(seg_x[min_i])
            out_y.append(seg_y[min_i])
        elif min_i < max_i:
            out_x.extend((seg_x[min_i], seg_x[max_i]))
            out_y.extend((seg_y[min_i], seg_y[max_i]))
        else:
            out_x.extend((seg_x[max_i], seg_x[min_i]))
            out_y.extend((seg_y[max_i], seg_y[min_i]))
    return out_x, out_y


class TelemetryPlotPanel(QWidget):
    """Stable real-time RPM, Setpoint, and Auto-Tuning oscillation plot."""

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("Jendela waktu:"))
        self.spWindowSec = QSpinBox()
        self.spWindowSec.setRange(WINDOW_SECONDS_MIN, WINDOW_SECONDS_MAX)
        self.spWindowSec.setValue(WINDOW_SECONDS_DEFAULT)
        self.spWindowSec.setSuffix(" s")
        toolbar.addWidget(self.spWindowSec)

        toolbar.addWidget(QLabel("Skala Y:"))
        self.cbYScale = QComboBox()
        self.cbYScale.addItems([f"Tetap ({RPM_MIN}..{RPM_MAX} RPM)", "Auto Halus"])
        toolbar.addWidget(self.cbYScale)

        self.lblPacketStats = QLabel("Hilang: 0 | Rusak: 0")
        self.lblPacketStats.setStyleSheet("color:#555;font-size:11px;")
        toolbar.addStretch(1)
        toolbar.addWidget(self.lblPacketStats)
        layout.addLayout(toolbar)

        self.plot = pg.PlotWidget()
        plot_item = self.plot.getPlotItem()
        plot_item.setLabel("left", "RPM")
        plot_item.setLabel("bottom", "Waktu (s)")
        plot_item.showGrid(x=True, y=True)
        plot_item.enableAutoRange(x=False, y=False)
        plot_item.setYRange(RPM_MIN - 20, RPM_MAX + 20, padding=0)
        plot_item.addLegend()

        self.cSp = self.plot.plot(
            pen=pg.mkPen("y", width=2, style=Qt.DashLine), name="Setpoint", connect="finite"
        )
        self.cRpm = self.plot.plot(pen=pg.mkPen("c", width=2), name="RPM", connect="finite")
        self.cTune = self.plot.plot(
            pen=pg.mkPen("#e67e22", width=2), name="Respons tuning", connect="finite"
        )

        self._smooth_y_min = float(RPM_MIN - 20)
        self._smooth_y_max = float(RPM_MAX + 20)

        self.cbYScale.currentIndexChanged.connect(self._on_yscale_changed)
        layout.addWidget(self.plot, 1)

    def _on_yscale_changed(self, idx):
        if idx == 0:
            self.plot.getPlotItem().setYRange(RPM_MIN - 20, RPM_MAX + 20, padding=0)

    def update_packet_stats(self, dropped, corrupt):
        self.lblPacketStats.setText(f"Hilang: {dropped} | Rusak: {corrupt}")
        if dropped > 0 or corrupt > 0:
            self.lblPacketStats.setStyleSheet("color:#c0392b;font-size:11px;font-weight:bold;")
        else:
            self.lblPacketStats.setStyleSheet("color:#555;font-size:11px;")

    def render_series(self, t_list, sp_list, rpm_list, tune_t, tune_rpm):
        """Render buffered telemetry at fixed FPS with rolling window and display downsampling."""
        window_s = float(self.spWindowSec.value())
        if t_list:
            t_end = t_list[-1]
            t_start = max(0.0, t_end - window_s)
            start_idx = 0
            for idx, tv in enumerate(t_list):
                if tv >= t_start:
                    start_idx = max(0, idx - 1)
                    break
            vt = t_list[start_idx:]
            vsp = sp_list[start_idx:]
            vrpm = rpm_list[start_idx:]

            dx_sp, dy_sp = _downsample_minmax(vt, vsp)
            dx_rpm, dy_rpm = _downsample_minmax(vt, vrpm)

            self.cSp.setData(dx_sp, dy_sp)
            self.cRpm.setData(dx_rpm, dy_rpm)

            x_right = max(window_s, t_end)
            self.plot.getPlotItem().setXRange(max(0.0, x_right - window_s), x_right, padding=0)

            if self.cbYScale.currentIndex() == 1:
                finite_vals = [v for v in (vsp + vrpm) if math.isfinite(v)]
                if finite_vals:
                    lo = min(finite_vals)
                    hi = max(finite_vals)
                    span = max(40.0, hi - lo)
                    target_lo = max(float(RPM_MIN - 20), lo - 0.15 * span)
                    target_hi = min(float(RPM_MAX + 30), hi + 0.15 * span)
                    self._smooth_y_min += 0.15 * (target_lo - self._smooth_y_min)
                    self._smooth_y_max += 0.15 * (target_hi - self._smooth_y_max)
                    self.plot.getPlotItem().setYRange(self._smooth_y_min, self._smooth_y_max, padding=0)
        else:
            self.cSp.setData([], [])
            self.cRpm.setData([], [])

        if tune_t:
            dt_x, dt_y = _downsample_minmax(tune_t, tune_rpm)
            self.cTune.setData(dt_x, dt_y)
        else:
            self.cTune.setData([], [])
