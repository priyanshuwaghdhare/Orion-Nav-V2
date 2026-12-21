"""Observe fresh voltage and latch a low-battery episode until recovery."""

import math


class BatteryReturn:
    def __init__(self):
        self.last_sample = 0.0
        self.low_samples = 0
        self.recovery_samples = 0
        self.triggered = False
        self.warned = False

    def observe(self, voltage, threshold, stamp, now):
        if stamp <= self.last_sample or not 0 <= now - stamp <= 1:
            return False
        if stamp - self.last_sample > 1:
            self.low_samples = self.recovery_samples = 0
        self.last_sample = stamp
        if not math.isfinite(voltage) or voltage <= 0 or threshold <= 0:
            self.low_samples = self.recovery_samples = 0
            return False
        if voltage <= threshold:
            self.low_samples += 1
            self.recovery_samples = 0
        else:
            self.low_samples = 0
            self.recovery_samples = self.recovery_samples + 1 if voltage >= threshold + .2 else 0
            if self.recovery_samples >= 5:
                self.triggered = self.warned = False
        return self.low_samples >= 5 and not self.triggered
