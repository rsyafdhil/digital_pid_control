import math
import unittest
import time

from relay_autotune import RelayTuneAnalysis
from motor_simulator import MotorSimulatorSerial


class RelayTuneAnalysisTests(unittest.TestCase):
    def test_computes_parallel_ziegler_nichols_gains_from_rpm_oscillation(self):
        analyzer = RelayTuneAnalysis(setpoint=90, relay_high_pwm=80)
        result = None
        for index in range(600):
            timestamp = index * 0.02
            rpm = 90 + 10 * math.sin(2 * math.pi * timestamp / 2)
            result = analyzer.add_sample(timestamp, rpm) or result

        self.assertIsNotNone(result)
        self.assertAlmostEqual(result["amplitude"], 10, delta=0.5)
        self.assertAlmostEqual(result["pu"], 2, delta=0.05)
        self.assertAlmostEqual(result["ku"], 160 / (math.pi * 10), delta=0.1)
        self.assertAlmostEqual(result["kp"], 0.6 * result["ku"])
        self.assertAlmostEqual(result["ki"], 1.2 * result["ku"] / result["pu"])
        self.assertAlmostEqual(result["kd"], 0.075 * result["ku"] * result["pu"])

    def test_rejects_flat_or_invalid_oscillation(self):
        analyzer = RelayTuneAnalysis(setpoint=90, relay_high_pwm=80)
        for index in range(500):
            result = analyzer.add_sample(index * 0.02, 90)

        self.assertIsNone(result)

    def test_virtual_motor_generates_relay_telemetry(self):
        simulator = MotorSimulatorSerial()
        simulator.write(b"TUNE START 90 80")

        data = bytearray()
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            while simulator.in_waiting:
                data.extend(simulator.read(4096))
            time.sleep(0.020)

        text = data.decode(errors="ignore")
        telemetry_lines = [
            line for line in text.splitlines()
            if line.startswith("T,")
        ]
        self.assertIn("A,TUNING", text)
        self.assertGreater(len(telemetry_lines), 300)


if __name__ == "__main__":
    unittest.main()
