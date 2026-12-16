import math
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import serial
from PySide6.QtWidgets import QApplication

sys.path.insert(0, os.path.dirname(__file__))

from config import (
    KB_MAX, KB_MIN, N_DEFAULT, N_MAX, N_MIN, PWM_MAX,
    RPM_MAX, RPM_MIN, TF_MAX, TF_MIN, TF_SAFE_MIN,
    TT_DEFAULT, TT_MAX, TT_MIN, TUNE_BUFFER_MAX, TUNE_MAX_RPM,
    compute_auto_anti_windup, compute_filter_tf_from_n,
)
from dashboard_auto import Dashboard
from motor_simulator import MotorSimulatorSerial
from panels import _downsample_minmax
from serial_client import SerialClient, TelemetrySample


def _get_app():
    app = QApplication.instance()
    if app is None:
        app = QApplication(["test"])
    return app


class DashboardIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = _get_app()

    @classmethod
    def tearDownClass(cls):
        cls.app.processEvents()
        cls.app.quit()

    def _new_dashboard(self, settings_path=None):
        if settings_path is None:
            tmp = tempfile.NamedTemporaryFile(suffix=".json", delete=False)
            tmp.close()
            settings_path = tmp.name
            self.addCleanup(lambda p=settings_path: os.path.exists(p) and os.remove(p))
        dash = Dashboard(simulator=True, settings_path=settings_path)
        self.addCleanup(lambda: (dash.close(), dash.deleteLater(), self.app.processEvents()))
        return dash

    def test_dashboard_groups_controls_into_two_tabs(self):
        dash = self._new_dashboard()

        self.assertEqual(dash.tabs.count(), 2)
        self.assertEqual(dash.tabs.tabText(0), "Kontrol PID")
        self.assertEqual(dash.tabs.tabText(1), "Anti-Windup & Filter D")
        self.assertGreaterEqual(dash.controlTab.layout().indexOf(dash.pidPanel), 0)
        self.assertGreaterEqual(dash.controlTab.layout().indexOf(dash.tunePanel), 0)
        self.assertGreaterEqual(dash.controlTab.layout().indexOf(dash.plotPanel), 0)
        self.assertGreaterEqual(dash.antiWindupTab.layout().indexOf(dash.awDfPanel), 0)
        self.assertIs(dash.plotPanel.spWindowSec.parentWidget(), dash.plotPanel)

    def test_plot_starts_with_zero_placeholder_until_telemetry_arrives(self):
        dash = self._new_dashboard()

        x_values, rpm_values = dash.cRpm.getData()
        self.assertEqual(list(x_values), [0.0, float(dash.plotPanel.spWindowSec.value())])
        self.assertEqual(list(rpm_values), [0.0, 0.0])

        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        dash.client._ser._append_line("T,100,100.0,90.0,50,0,1")
        dash.poll()
        dash._render_plot()

        _, rpm_values = dash.cRpm.getData()
        self.assertEqual(list(rpm_values), [90.0])

    def test_plot_rebases_when_firmware_millis_resets(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()

        before_reset = [
            TelemetrySample(300.0, 100.0, 90.0, 50, False, 1),
            TelemetrySample(300.02, 100.0, 92.0, 50, False, 2),
        ]
        with patch.object(dash.client, "poll", return_value=(before_reset, [])):
            dash.poll()
        last_time_before_reset = dash.t[-1]

        after_reset = [
            TelemetrySample(0.02, 100.0, 94.0, 50, False, 1),
            TelemetrySample(0.04, 100.0, 96.0, 50, False, 2),
        ]
        with patch.object(dash.client, "poll", return_value=(after_reset, [])):
            dash.poll()

        self.assertGreater(dash.t[-1], last_time_before_reset)
        self.assertTrue(any(math.isnan(value) for value in dash.rpm))

    def test_rpm_max_raised_by_800_across_config_slider_and_simulator(self):
        self.assertEqual(RPM_MAX, 1000)
        self.assertEqual(TUNE_MAX_RPM, 1000)
        dash = self._new_dashboard()
        self.assertEqual(dash.spControl.slider.maximum(), 1000)

        sim = MotorSimulatorSerial()
        sim.write(b"SP 950\n")
        self.assertEqual(sim.setpoint, 950.0)
        sim.write(b"SP 1500\n")
        self.assertEqual(sim.setpoint, 1000.0)

    def test_slider_and_numeric_input_two_way_sync_and_validation(self):
        dash = self._new_dashboard()
        sp_ctrl = dash.spControl
        sent = []
        sp_ctrl.setpointSent.connect(sent.append)

        self.assertEqual(sp_ctrl.slider.minimum(), RPM_MIN)
        self.assertEqual(sp_ctrl.slider.maximum(), RPM_MAX)

        # Slide -> numeric box updates and release always emits final value
        sp_ctrl.slider.setValue(650)
        self.assertEqual(sp_ctrl.spInput.text(), "650")
        sp_ctrl.slider.sliderReleased.emit()
        self.assertEqual(sent[-1], 650)

        # Out-of-bounds input -> clamped + visual feedback shown
        sp_ctrl.spInput.setText("1500")
        sp_ctrl._text_dirty = True
        sp_ctrl.spInput.returnPressed.emit()
        self.assertEqual(sp_ctrl.value(), RPM_MAX)
        self.assertEqual(sp_ctrl.slider.value(), RPM_MAX)
        self.assertEqual(sp_ctrl.spInput.text(), str(RPM_MAX))
        self.assertFalse(sp_ctrl.lblFeedback.isHidden())
        self.assertEqual(sent[-1], RPM_MAX)

        # Negative out-of-bounds on blur -> clamped to RPM_MIN
        sp_ctrl.spInput.setText("-50")
        sp_ctrl._text_dirty = True
        sp_ctrl.spInput.focusLost.emit()
        self.assertEqual(sp_ctrl.value(), RPM_MIN)
        self.assertEqual(sp_ctrl.slider.value(), RPM_MIN)
        self.assertEqual(sent[-1], RPM_MIN)

        # Non-numeric input -> rejected and reverted to last valid value
        count_before = len(sent)
        sp_ctrl.spInput.setText("abc")
        sp_ctrl._text_dirty = True
        sp_ctrl.spInput.returnPressed.emit()
        self.assertEqual(sp_ctrl.spInput.text(), str(RPM_MIN))
        self.assertEqual(len(sent), count_before)

    def test_slider_throttles_and_always_sends_final_on_release(self):
        dash = self._new_dashboard()
        sp_ctrl = dash.spControl
        sent = []
        sp_ctrl.setpointSent.connect(sent.append)

        for val in range(50, 500, 25):
            sp_ctrl.slider.setValue(val)
        self.assertLess(len(sent), 5)

        sp_ctrl.slider.setValue(780)
        sp_ctrl.slider.sliderReleased.emit()
        self.assertEqual(sent[-1], 780)

    def test_simulator_anti_windup_saturation_and_no_derivative_kick(self):
        sim = MotorSimulatorSerial()
        sim.write(b"KP 5.0\nKI 10.0\nKD 1.0\nKB 2.0\nTF 0.05\nSP 1000\n")

        sim._update(0.020)
        self.assertTrue(sim.saturated)
        self.assertEqual(sim.output_pct, PWM_MAX)

        for _ in range(100):
            sim._update(0.020)
        self.assertLessEqual(abs(sim.integ), PWM_MAX)

        d_filt_before = sim.d_filt
        sim.write(b"SP 200\n")
        sim._update(0.020)
        self.assertLess(abs(sim.d_filt - d_filt_before), 50.0)

        sim.write(b"SP 9999\nKB 999\nTF -5\n")
        self.assertEqual(sim.setpoint, RPM_MAX)
        self.assertEqual(sim.kb, KB_MAX)
        self.assertEqual(sim.tf, TF_MIN)
        sim.write(b"SP -10\nKB -3\nTF 99\n")
        self.assertEqual(sim.setpoint, RPM_MIN)
        self.assertEqual(sim.kb, KB_MIN)
        self.assertEqual(sim.tf, TF_MAX)

    def test_serial_client_parses_legacy_saturated_seq_and_counts_drops(self):
        client = SerialClient()
        sim = MotorSimulatorSerial()
        client._ser = sim
        sim._append_line("T,1000,120.0,118.5,255")          # legacy 5-field
        sim._append_line("T,1020,120.0,119.0,140,0,10")     # 7-field with seq=10
        sim._append_line("T,1040,180.0,120.0,255,1,13")     # seq=13 -> 2 dropped (11,12)
        sim._append_line("T,bad,line")                      # corrupt

        samples, statuses = client.poll()
        self.assertEqual(statuses, [])
        self.assertEqual(len(samples), 3)
        self.assertTrue(samples[0].saturated)
        self.assertIsNone(samples[0].seq)
        self.assertFalse(samples[1].saturated)
        self.assertEqual(samples[1].seq, 10)
        self.assertTrue(samples[2].saturated)
        self.assertEqual(samples[2].seq, 13)
        self.assertEqual(client.dropped_packets, 2)
        self.assertEqual(client.corrupt_lines, 1)
        client.disconnect()

    def test_graph_gap_handling_downsampling_and_full_autotune_buffer(self):
        self.assertGreaterEqual(TUNE_BUFFER_MAX, 4500)
        xs = [i * 0.02 for i in range(1500)]
        ys = [100.0 * math.sin(i * 0.05) for i in range(1500)]
        dx, dy = _downsample_minmax(xs, ys, max_points=600)
        self.assertLessEqual(len(dx), 600)
        self.assertGreater(max(dy), 95.0)
        self.assertLess(min(dy), -95.0)

        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        dash.client._ser._append_line("T,100,100.0,90.0,50,0,1")
        dash.client._ser._append_line("T,1200,100.0,95.0,50,0,2")  # > 0.25s gap
        dash.poll()
        self.assertTrue(any(math.isnan(v) for v in dash.rpm))

    def test_hardware_sync_on_reconnect_and_saturation_indicator(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        self.assertGreaterEqual(idx, 0)
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        self.assertTrue(dash.client.is_connected)

        dash.client._ser._append_line("T,5000,645.0,510.0,255,1,1")
        dash.poll()
        self.assertEqual(dash.spControl.value(), 645)
        self.assertEqual(dash.spControl.slider.value(), 645)
        self.assertEqual(dash.spControl.spInput.text(), "645")
        self.assertEqual(dash.pidPanel.lblSaturated.text(), "SATURATED")
        self.assertEqual(dash.awDfPanel.lblAwSat.text(), "SATURATED")

        # Verify CFG sync updates firmware values in panel
        dash.client._ser._append_line("C,0.5000,1.0000,0.0000,2.5000,0.0800")
        dash.poll()
        self.assertAlmostEqual(dash.kb.value(), 2.5, places=3)
        self.assertAlmostEqual(dash.tf.value(), 0.08, places=4)

        dash.toggleConnect()
        self.assertFalse(dash.client.is_connected)
        dash.toggleConnect()
        dash.client._ser._append_line("T,100,80.0,79.0,90,0,1")
        dash.poll()
        self.assertEqual(dash.spControl.value(), 80)
        self.assertEqual(dash.pidPanel.lblSaturated.text(), "Normal")

    def test_autotune_auto_applies_recalculates_aw_df_and_supports_undo(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()

        dash.client._ser._append_line("T,20,90.0,0.0,0,0,1")
        dash.poll()
        dash.spControl.set_value_silent(90)

        # Anti-Windup in Auto, Filter D in Manual (should stay untouched by Auto-Tuning)
        dash.awDfPanel.rbAwAuto.setChecked(True)
        dash.awDfPanel.rbDfManual.setChecked(True)
        dash.awDfPanel.nField.edit.setText("15")
        dash.awDfPanel.nField._dirty = True
        dash.awDfPanel.nField.edit.returnPressed.emit()
        manual_tf_before = dash.tf.value()

        orig_kp, orig_ki, orig_kd = dash.kp.value(), dash.ki.value(), dash.kd.value()

        dash.start_tuning()
        self.assertTrue(dash.tuning)
        self.assertFalse(dash.spControl.slider.isEnabled())
        self.assertFalse(dash.awDfPanel.rbAwAuto.isEnabled())

        # Cancel keeps old parameters
        dash.cancel_tuning()
        self.assertFalse(dash.tuning)
        self.assertEqual(dash.kp.value(), orig_kp)

        # Full auto-tuning run auto-applies without Apply button
        dash.start_tuning()
        sim = dash.client._ser
        sim.integ = 42.0
        sim.d_filt = 15.0
        for _ in range(900):
            sim._update(0.020)
            dash.poll()
            if not dash.tuning:
                break

        self.assertFalse(dash.tuning)
        self.assertNotAlmostEqual(dash.kp.value(), orig_kp, places=2)
        self.assertTrue(sim.pid_mode)
        self.assertEqual(sim.integ, 0.0)
        self.assertEqual(sim.d_filt, 0.0)
        self.assertTrue(dash.btnUndoTune.isEnabled())
        # Manual D-Filter Tf was NOT modified by auto-tuning; Auto AW Kb WAS updated
        self.assertAlmostEqual(dash.tf.value(), manual_tf_before, places=4)
        _, expected_kb = compute_auto_anti_windup(dash.kp.value(), dash.ki.value(), dash.kd.value())
        self.assertAlmostEqual(dash.kb.value(), expected_kb, places=3)

        # Undo restores original Kp, Ki, Kd
        dash.undo_tuning_result()
        self.assertAlmostEqual(dash.kp.value(), orig_kp, places=3)
        self.assertAlmostEqual(dash.ki.value(), orig_ki, places=3)
        self.assertAlmostEqual(dash.kd.value(), orig_kd, places=3)
        self.assertFalse(dash.btnUndoTune.isEnabled())

    def test_aw_df_formulas_edge_cases_and_persistence(self):
        # Edge cases: Kp=0, Ki=0, Kd=0 never divide by zero
        tt0, kb0 = compute_auto_anti_windup(0.0, 0.0, 0.0)
        self.assertEqual(tt0, TT_DEFAULT)
        self.assertAlmostEqual(kb0, 1.0 / TT_DEFAULT, places=4)

        tt_no_d, _ = compute_auto_anti_windup(2.0, 4.0, 0.0)
        self.assertAlmostEqual(tt_no_d, 0.5, places=4)  # Tt = Ti = 2/4 = 0.5

        tt_full, kb_full = compute_auto_anti_windup(2.0, 2.0, 0.5)
        # Ti = 1.0, Td = 0.25 => Tt = sqrt(0.25) = 0.5, Kb = 2.0
        self.assertAlmostEqual(tt_full, 0.5, places=4)
        self.assertAlmostEqual(kb_full, 2.0, places=4)

        td0, tf0 = compute_filter_tf_from_n(0.0, 1.0, N_DEFAULT)
        self.assertEqual(td0, 0.0)
        self.assertGreaterEqual(tf0, TF_SAFE_MIN)

        td_ok, tf_ok = compute_filter_tf_from_n(1.0, 1.0, 10.0)
        self.assertAlmostEqual(td_ok, 1.0, places=4)
        self.assertAlmostEqual(tf_ok, 0.1, places=4)

        # Persistence across Dashboard instances
        tmp = tempfile.NamedTemporaryFile(suffix=".json", delete=False)
        tmp.close()
        self.addCleanup(lambda: os.path.exists(tmp.name) and os.remove(tmp.name))

        d1 = self._new_dashboard(settings_path=tmp.name)
        d1.awDfPanel.rbAwManual.setChecked(True)
        d1.awDfPanel.ttField.edit.setText("2.5")
        d1.awDfPanel.ttField._dirty = True
        d1.awDfPanel.ttField.edit.returnPressed.emit()
        d1.awDfPanel.rbDfManual.setChecked(True)
        d1.awDfPanel.nField.edit.setText("18")
        d1.awDfPanel.nField._dirty = True
        d1.awDfPanel.nField.edit.returnPressed.emit()

        # Out-of-bounds manual N clamped to N_MAX, invalid rejected
        d1.awDfPanel.nField.edit.setText("99")
        d1.awDfPanel.nField._dirty = True
        d1.awDfPanel.nField.edit.returnPressed.emit()
        self.assertEqual(d1.awDfPanel.nField.value(), N_MAX)
        d1.awDfPanel.nField.edit.setText("bad")
        d1.awDfPanel.nField._dirty = True
        d1.awDfPanel.nField.edit.returnPressed.emit()
        self.assertEqual(d1.awDfPanel.nField.value(), N_MAX)

        d2 = self._new_dashboard(settings_path=tmp.name)
        self.assertEqual(d2.awDfPanel.aw_mode(), "manual")
        self.assertAlmostEqual(d2.awDfPanel.ttField.value(), 2.5, places=3)
        self.assertEqual(d2.awDfPanel.df_mode(), "manual")
        self.assertAlmostEqual(d2.awDfPanel.nField.value(), N_MAX, places=2)

    def test_waiting_for_telemetry_gates_pid_controls_until_first_packet(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()

        self.assertFalse(dash.telemetry_seen)
        self.assertFalse(dash.spControl.slider.isEnabled())
        self.assertFalse(dash.btnStart.isEnabled())
        self.assertFalse(dash.awDfPanel.rbAwAuto.isEnabled())

        dash.client._ser._append_line("T,20,0.0,0.0,0,0,1")
        dash.poll()
        self.assertTrue(dash.telemetry_seen)
        self.assertTrue(dash.spControl.slider.isEnabled())
        self.assertTrue(dash.btnStart.isEnabled())
        self.assertTrue(dash.awDfPanel.rbAwAuto.isEnabled())

    def test_serial_write_timeout_disconnects_cleanly_without_crashing(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        dash.client._ser._append_line("T,20,0.0,0.0,0,0,1")
        dash.poll()

        def failing_write(_data):
            raise serial.SerialTimeoutException("Write timeout")

        dash.client._ser.write = failing_write
        dash.sendSetpoint(100)
        self.assertFalse(dash.client.is_connected)
        self.assertIn("Write timeout", dash.lblStatus.text())


if __name__ == "__main__":
    unittest.main()
