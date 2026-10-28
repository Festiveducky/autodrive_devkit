"""Unwrap Unity lap timing into a monotonic simulation clock, never host elapsed time."""

import math


class SimulatorClock:
    def __init__(self):
        self.lap = self.elapsed = self.stamp_ns = None
        self.origin_ns = 1_000_000_000  # Avoid ROS time zero's 'latest transform' meaning.
        self.epoch = 0

    def update(self, lap, elapsed, last_lap):
        if (not isinstance(lap, int) or lap < 0 or not math.isfinite(elapsed) or elapsed < 0):
            raise ValueError('invalid simulator lap clock')
        current = round(elapsed*1e9)
        if self.lap is not None:
            if lap < self.lap or (lap == self.lap and elapsed < self.elapsed-.05):
                self.epoch += 1
                self.origin_ns = self.stamp_ns+1_000_000-current
            elif lap == self.lap+1:
                if not math.isfinite(last_lap) or last_lap < self.elapsed-.05:
                    raise ValueError('inconsistent lap rollover clock')
                self.origin_ns += round(last_lap*1e9)
            elif lap > self.lap+1:
                raise ValueError('missing lap duration; cannot reconstruct simulation time')
        stamp = self.origin_ns+current
        if self.stamp_ns is not None and stamp < self.stamp_ns:
            if self.stamp_ns-stamp > 2_000_000:
                raise ValueError('reversed simulator clock')
            stamp = self.stamp_ns  # Float telemetry rounding never moves ROS time backwards.
        fresh = stamp != self.stamp_ns
        self.lap, self.elapsed, self.stamp_ns = lap, elapsed, stamp
        return stamp, fresh
