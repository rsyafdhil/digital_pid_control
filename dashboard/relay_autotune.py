import math


class RelayTuneAnalysis:
    """Extract settled oscillation metrics from firmware RPM samples."""

    def __init__(self, setpoint, relay_high_pwm):
        self.setpoint = float(setpoint)
        self.relay_amplitude = float(relay_high_pwm) / 2.0
        self.hysteresis = max(2.0, self.setpoint * 0.02)
        self.direction = 0
        self.extreme = None
        self.peaks = []
        self.troughs = []

    def add_sample(self, timestamp, rpm):
        sample = (float(timestamp), float(rpm))
        if self.extreme is None:
            self.extreme = sample
            return None

        if self.direction == 0:
            if sample[1] > self.extreme[1]:
                self.direction = 1
                self.extreme = sample
            elif sample[1] < self.extreme[1]:
                self.direction = -1
                self.extreme = sample
            return None

        if self.direction > 0:
            if sample[1] >= self.extreme[1]:
                self.extreme = sample
            elif self.extreme[1] - sample[1] >= self.hysteresis:
                self.peaks.append(self.extreme)
                self.peaks = self.peaks[-6:]
                self.extreme = sample
                self.direction = -1
        else:
            if sample[1] <= self.extreme[1]:
                self.extreme = sample
            elif sample[1] - self.extreme[1] >= self.hysteresis:
                self.troughs.append(self.extreme)
                self.troughs = self.troughs[-6:]
                self.extreme = sample
                self.direction = 1

        return self.result()

    def result(self):
        if len(self.peaks) < 4 or len(self.troughs) < 3:
            return None

        peaks = self.peaks[-4:]
        troughs = self.troughs[-3:]
        periods = [
            peaks[index][0] - peaks[index - 1][0]
            for index in range(1, len(peaks))
        ]
        pu = sum(periods) / len(periods)
        peak_level = sum(point[1] for point in peaks) / len(peaks)
        trough_level = sum(point[1] for point in troughs) / len(troughs)
        amplitude = (peak_level - trough_level) / 2.0

        if amplitude < max(2.0, self.setpoint * 0.01) or pu <= 0:
            return None
        if max(periods) - min(periods) > pu * 0.35:
            return None
        if max(point[1] for point in peaks) - min(point[1] for point in peaks) > amplitude:
            return None
        if max(point[1] for point in troughs) - min(point[1] for point in troughs) > amplitude:
            return None

        ku = (4.0 * self.relay_amplitude) / (math.pi * amplitude)
        return {
            "ku": ku,
            "pu": pu,
            "kp": 0.6 * ku,
            "ki": 1.2 * ku / pu,
            "kd": 0.075 * ku * pu,
            "amplitude": amplitude,
        }
