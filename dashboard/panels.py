"""Modular UI panels for the unified PID Motor DC dashboard."""

import math
import time

import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QComboBox, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
    QLabel, QLineEdit, QPushButton, QSlider, QSpinBox, QVBoxLayout, QWidget
)

if __package__:
    from .config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN, SP_SYNC_GRACE_SEC, SP_THROTTLE_MS,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TUNE_DEFAULT_PWM, TUNE_MAX_PWM, TUNE_MIN_PWM,
        clamp,
    )
else:
    from config import (
        KB_DEFAULT, KB_MAX, KB_MIN,
        KD_DEFAULT, KI_DEFAULT, KP_DEFAULT,
        PID_GAIN_MAX, PID_GAIN_MIN, PWM_MAX,
        RPM_MAX, RPM_MIN, SP_SYNC_GRACE_SEC, SP_THROTTLE_MS,
        TF_DEFAULT, TF_MAX, TF_MIN,
        TUNE_DEFAULT_PWM, TUNE_MAX_PWM, TUNE_MIN_PWM,
        clamp,
    )


class _NumericSetpointInput(QLineEdit):
    """QLineEdit that emits focusLost when blurred."""
    focusLost = Signal()

    def focusOutEvent(self, event):
        super().focusOutEvent(event)
        self.focusLost.emit()


class SetpointControl(QWidget):
    """Synchronized live RPM slider + bounded numeric input with throttling."""

    setpointSent = Signal(int)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._last_valid_sp = RPM_MIN
        self._last_sent_time = 0.0
        self._last_sent_value = None
        self._pending_sp = None
        self._text_dirty = False
        self._last_user_send_monotonic = 0.0

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(2)

        row = QHBoxLayout()
        self.lblTitle = QLabel(f"Setpoint RPM ({RPM_MIN}..{RPM_MAX}):")
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(RPM_MIN, RPM_MAX)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(10)
        self.slider.setTracking(True)  # live updates while dragging (like HTML input event)
        self.slider.setValue(RPM_MIN)

        self.spInput = _NumericSetpointInput(str(RPM_MIN))
        self.spInput.setFixedWidth(72)
        self.spInput.setAlignment(Qt.AlignRight)
        self.spInput.setToolTip(f"Masukkan RPM antara {RPM_MIN} dan {RPM_MAX}, lalu tekan Enter")

        row.addWidget(self.lblTitle)
        row.addWidget(self.slider, 1)
        row.addWidget(self.spInput)
        row.addWidget(QLabel("RPM"))
        layout.addLayout(row)

        self.lblFeedback = QLabel("")
        self.lblFeedback.setStyleSheet("color:#b35c00;font-size:11px;")
        self.lblFeedback.setVisible(False)
        layout.addWidget(self.lblFeedback)

        self._throttle_timer = QTimer(self)
        self._throttle_timer.setSingleShot(True)
        self._throttle_timer.timeout.connect(self._flush_pending_slider)

        self._feedback_timer = QTimer(self)
        self._feedback_timer.setSingleShot(True)
        self._feedback_timer.timeout.connect(self._clear_feedback)

        self.slider.valueChanged.connect(self._on_slider_input)
        self.slider.sliderReleased.connect(self._on_slider_released)
        self.spInput.textEdited.connect(self._on_text_edited)
        self.spInput.returnPressed.connect(self._commit_text_input)
        self.spInput.focusLost.connect(self._commit_text_input)

    def value(self):
        return self._last_valid_sp

    def set_enabled(self, enabled):
        self.slider.setEnabled(enabled)
        self.spInput.setEnabled(enabled)

    def set_value_silent(self, val):
        """Programmatically set slider and numeric box without emitting setpointSent."""
        clamped = int(round(clamp(val, RPM_MIN, RPM_MAX)))
        self._throttle_timer.stop()
        self._pending_sp = None
        self._last_valid_sp = clamped
        self._text_dirty = False

        self.slider.blockSignals(True)
        self.slider.setValue(clamped)
        self.slider.blockSignals(False)

        self.spInput.blockSignals(True)
        self.spInput.setText(str(clamped))
        self.spInput.blockSignals(False)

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
        self._text_dirty = False
        self.spInput.blockSignals(True)
        self.spInput.setText(str(clamped))
        self.spInput.blockSignals(False)
        self._schedule_throttled_send(clamped)

    def _on_slider_released(self):
        self._throttle_timer.stop()
        val = int(clamp(self.slider.value(), RPM_MIN, RPM_MAX))
        self._pending_sp = None
        self._emit_setpoint(val)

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

    def _on_text_edited(self, _text):
        self._text_dirty = True

    def _commit_text_input(self):
        if not self._text_dirty and self.spInput.text().strip() == str(self._last_valid_sp):
            return
        raw = self.spInput.text().strip()
        self._text_dirty = False
        try:
            parsed = float(raw)
        except ValueError:
            self._revert_invalid_input("Input harus angka; dikembalikan ke nilai terakhir.")
            return

        if not math.isfinite(parsed):
            self._revert_invalid_input("Input tidak valid; dikembalikan ke nilai terakhir.")
            return

        rounded = int(round(parsed))
        clamped = int(clamp(rounded, RPM_MIN, RPM_MAX))
        if rounded != clamped:
            self._show_feedback(
                f"Nilai {raw} di luar batas aman, dikoreksi ke {clamped} RPM ({RPM_MIN}..{RPM_MAX}).",
                is_error=False,
            )

        self.set_value_silent(clamped)
        self._emit_setpoint(clamped)

    def _revert_invalid_input(self, message):
        self.spInput.blockSignals(True)
        self.spInput.setText(str(self._last_valid_sp))
        self.spInput.blockSignals(False)
        self._show_feedback(message, is_error=True)

    def _show_feedback(self, message, is_error=False):
        if is_error:
            self.spInput.setStyleSheet("border:1px solid #c0392b;background:#fdecea;")
            self.lblFeedback.setStyleSheet("color:#c0392b;font-size:11px;font-weight:bold;")
        else:
            self.spInput.setStyleSheet("border:1px solid #e67e22;background:#fef5e7;")
            self.lblFeedback.setStyleSheet("color:#b35c00;font-size:11px;font-weight:bold;")
        self.lblFeedback.setText(message)
        self.lblFeedback.setVisible(True)
        self._feedback_timer.start(2000)

    def _clear_feedback(self):
        self.spInput.setStyleSheet("")
        self.lblFeedback.setVisible(False)
        self.lblFeedback.setText("")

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
    """Unified PID gains, anti-windup Kb, derivative filter Tf, live RPM slider, and status."""

    def __init__(self, parent=None):
        super().__init__("Kontrol PID & Setpoint", parent)
        layout = QVBoxLayout(self)

        # --- PID + Anti-Windup + Derivative Filter parameters ---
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

        self.kb = QDoubleSpinBox()
        self.kb.setDecimals(2)
        self.kb.setRange(KB_MIN, KB_MAX)
        self.kb.setSingleStep(0.1)
        self.kb.setValue(KB_DEFAULT)
        self.kb.setToolTip("Back-Calculation Anti-Windup gain Kb (1/s), 0 = fallback kondisional")

        self.tf = QDoubleSpinBox()
        self.tf.setDecimals(3)
        self.tf.setRange(TF_MIN, TF_MAX)
        self.tf.setSingleStep(0.01)
        self.tf.setValue(TF_DEFAULT)
        self.tf.setToolTip("Konstanta waktu Low-Pass Filter komponen D (detik), 0 = tanpa filter")

        fields = [
            ("Kp", self.kp),
            ("Ki", self.ki),
            ("Kd", self.kd),
            ("Kb (Anti-Windup)", self.kb),
            ("Tf (D-Filter s)", self.tf),
        ]
        for i, (name, widget) in enumerate(fields):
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
        for w in (self.kp, self.ki, self.kd, self.kb, self.tf, self.btnApply, self.btnStart):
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


class AutoTunePanel(QGroupBox):
    """Relay feedback Ziegler-Nichols Auto-Tuning panel."""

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
        self.btnApplyTune = QPushButton("Apply Parameters")
        self.btnDiscardTune = QPushButton("Discard")
        self.btnApplyTune.setEnabled(False)
        self.btnDiscardTune.setEnabled(False)

        resultRow.addWidget(self.lblTuneResult, 1)
        resultRow.addWidget(self.btnApplyTune)
        resultRow.addWidget(self.btnDiscardTune)
        layout.addLayout(resultRow)


class TelemetryPlotPanel(QWidget):
    """Real-time RPM, Setpoint, and Auto-Tuning oscillation plot."""

    def __init__(self, parent=None):
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self.plot = pg.PlotWidget()
        self.plot.setLabel("left", "RPM")
        self.plot.setLabel("bottom", "Waktu (s)")
        self.plot.showGrid(x=True, y=True)
        self.plot.addLegend()

        self.cSp = self.plot.plot(
            pen=pg.mkPen("y", width=2, style=Qt.DashLine), name="Setpoint"
        )
        self.cRpm = self.plot.plot(pen=pg.mkPen("c", width=2), name="RPM")
        self.cTune = self.plot.plot(pen=pg.mkPen("#e67e22", width=2), name="Respons tuning")
        layout.addWidget(self.plot, 1)
