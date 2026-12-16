import os
import sys
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import serial
from PySide6.QtWidgets import QApplication

sys.path.insert(0, os.path.dirname(__file__))

from config import KB_MAX, KB_MIN, PWM_MAX, RPM_MAX, RPM_MIN, TF_MAX, TF_MIN
from dashboard_auto import Dashboard
from motor_simulator import MotorSimulatorSerial
from serial_client import SerialClient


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

    def _new_dashboard(self):
        dash = Dashboard(simulator=True)
        self.addCleanup(lambda: (dash.close(), dash.deleteLater(), self.app.processEvents()))
        return dash

    def test_slider_and_numeric_input_two_way_sync_and_validation(self):
        dash = self._new_dashboard()
        sp_ctrl = dash.spControl
        sent = []
        sp_ctrl.setpointSent.connect(sent.append)

        self.assertEqual(sp_ctrl.slider.minimum(), RPM_MIN)
        self.assertEqual(sp_ctrl.slider.maximum(), RPM_MAX)

        # Slide -> numeric box updates and release always emits final value
        sp_ctrl.slider.setValue(120)
        self.assertEqual(sp_ctrl.spInput.text(), "120")
        sp_ctrl.slider.sliderReleased.emit()
        self.assertEqual(sent[-1], 120)

        # Out-of-bounds input -> clamped + visual feedback shown
        sp_ctrl.spInput.setText("999")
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
        dash.close()

    def test_slider_throttles_and_always_sends_final_on_release(self):
        dash = self._new_dashboard()
        sp_ctrl = dash.spControl
        sent = []
        sp_ctrl.setpointSent.connect(sent.append)

        # Rapid bursts within <75 ms should be throttled
        for val in range(10, 80, 5):
            sp_ctrl.slider.setValue(val)
        self.assertLess(len(sent), 5)

        # Releasing slider immediately flushes final value
        sp_ctrl.slider.setValue(95)
        sp_ctrl.slider.sliderReleased.emit()
        self.assertEqual(sent[-1], 95)
        dash.close()

    def test_simulator_anti_windup_saturation_and_no_derivative_kick(self):
        sim = MotorSimulatorSerial()
        sim.write(b"KP 5.0\nKI 10.0\nKD 1.0\nKB 2.0\nTF 0.05\nSP 200\n")

        # Step up to 200 RPM with high Kp -> should hit saturation at 255
        sim._update(0.020)
        self.assertTrue(sim.saturated)
        self.assertEqual(sim.output_pct, PWM_MAX)

        # Even after sustained saturation, integral remains bounded by anti-windup
        for _ in range(100):
            sim._update(0.020)
        self.assertLessEqual(abs(sim.integ), PWM_MAX)

        # Sudden setpoint drop from 200 -> 50: derivative on measurement must NOT kick
        d_filt_before = sim.d_filt
        sim.write(b"SP 50\n")
        sim._update(0.020)
        # Since rpm only changes smoothly, d_filt cannot jump discontinuously
        self.assertLess(abs(sim.d_filt - d_filt_before), 20.0)

        # Clamping checks for SP, KB, TF
        sim.write(b"SP 999\nKB 999\nTF -5\n")
        self.assertEqual(sim.setpoint, RPM_MAX)
        self.assertEqual(sim.kb, KB_MAX)
        self.assertEqual(sim.tf, TF_MIN)
        sim.write(b"SP -10\nKB -3\nTF 99\n")
        self.assertEqual(sim.setpoint, RPM_MIN)
        self.assertEqual(sim.kb, KB_MIN)
        self.assertEqual(sim.tf, TF_MAX)

    def test_serial_client_parses_legacy_and_saturated_telemetry(self):
        client = SerialClient()
        sim = MotorSimulatorSerial()
        client._ser = sim
        sim._append_line("T,1000,120.0,118.5,255")
        sim._append_line("T,1020,120.0,119.0,140,0")
        sim._append_line("T,1040,180.0,120.0,255,1")

        samples, statuses = client.poll()
        self.assertEqual(statuses, [])
        self.assertEqual(len(samples), 3)
        self.assertTrue(samples[0].saturated)
        self.assertFalse(samples[1].saturated)
        self.assertTrue(samples[2].saturated)
        client.disconnect()

    def test_hardware_sync_on_reconnect_and_saturation_indicator(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        self.assertGreaterEqual(idx, 0)
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        self.assertTrue(dash.client.is_connected)

        # Simulate hardware/controller already running at SP=145 and saturated
        dash.client._ser._append_line("T,5000,145.0,110.0,255,1")
        dash.poll()
        self.assertEqual(dash.spControl.value(), 145)
        self.assertEqual(dash.spControl.slider.value(), 145)
        self.assertEqual(dash.spControl.spInput.text(), "145")
        self.assertEqual(dash.pidPanel.lblSaturated.text(), "SATURATED")

        # Disconnect and reconnect: UI syncs again to incoming controller setpoint
        dash.toggleConnect()
        self.assertFalse(dash.client.is_connected)
        dash.toggleConnect()
        dash.client._ser._append_line("T,100,80.0,79.0,90,0")
        dash.poll()
        self.assertEqual(dash.spControl.value(), 80)
        self.assertEqual(dash.pidPanel.lblSaturated.text(), "Normal")
        dash.close()

    def test_autotune_locks_slider_and_resets_state_on_apply(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()

        # Feed initial telemetry so dashboard knows board is live
        dash.client._ser._append_line("T,20,90.0,0.0,0,0")
        dash.poll()
        dash.spControl.set_value_silent(90)

        dash.start_tuning()
        self.assertTrue(dash.tuning)
        self.assertFalse(dash.spControl.slider.isEnabled())
        self.assertFalse(dash.spControl.spInput.isEnabled())

        # Cancel tuning re-enables slider and input
        dash.cancel_tuning()
        self.assertFalse(dash.tuning)
        self.assertTrue(dash.spControl.slider.isEnabled())
        self.assertTrue(dash.spControl.spInput.isEnabled())

        # Run full auto-tuning cycle until completed
        dash.start_tuning()
        sim = dash.client._ser
        sim.integ = 42.0
        sim.d_filt = 15.0
        for step in range(900):
            sim._update(0.020)
            dash.poll()
            if dash.tuning_result is not None and not dash.tuning:
                break

        self.assertIsNotNone(dash.tuning_result)
        self.assertTrue(dash.spControl.slider.isEnabled())
        self.assertTrue(dash.spControl.spInput.isEnabled())

        # Apply parameters resets integral and D-filter state cleanly
        sim.integ = 50.0
        sim.d_filt = 25.0
        dash.apply_tuning_result()
        self.assertEqual(sim.integ, 0.0)
        self.assertEqual(sim.d_filt, 0.0)

    def test_waiting_for_telemetry_gates_pid_controls_until_first_packet(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()

        # Before telemetry arrives, controls are disabled so board reset isn't flooded
        self.assertFalse(dash.telemetry_seen)
        self.assertFalse(dash.spControl.slider.isEnabled())
        self.assertFalse(dash.btnStart.isEnabled())

        # Once telemetry arrives, controls are enabled
        dash.client._ser._append_line("T,20,0.0,0.0,0,0")
        dash.poll()
        self.assertTrue(dash.telemetry_seen)
        self.assertTrue(dash.spControl.slider.isEnabled())
        self.assertTrue(dash.btnStart.isEnabled())

    def test_serial_write_timeout_disconnects_cleanly_without_crashing(self):
        dash = self._new_dashboard()
        idx = dash.cbPort.findText("SIMULATOR")
        dash.cbPort.setCurrentIndex(idx)
        dash.toggleConnect()
        dash.client._ser._append_line("T,20,0.0,0.0,0,0")
        dash.poll()

        def failing_write(_data):
            raise serial.SerialTimeoutException("Write timeout")

        dash.client._ser.write = failing_write
        dash.sendSetpoint(100)
        self.assertFalse(dash.client.is_connected)
        self.assertIn("Write timeout", dash.lblStatus.text())
        dash.close()


if __name__ == "__main__":
    unittest.main()
