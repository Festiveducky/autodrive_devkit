"""Bounded experimental pace ladder; cannot arm a stopped car or publish actuators."""

import math


class PaceSchedule:
    def __init__(self, length, initial=1., maximum=6., step=.5, laps_per_stage=2):
        if (not all(math.isfinite(v) and v > 0 for v in (length, initial, maximum, step))
                or maximum < initial or step > .5 or laps_per_stage < 1):
            raise ValueError('invalid bounded pace experiment')
        self.length, self.pace, self.maximum = length, initial, maximum
        self.step, self.laps_per_stage = step, laps_per_stage
        self.start_progress = self.start_lap = self.healthy_since = None
        # A fixed-pace validation still needs complete laps. The short joining
        # segment only permits a first increase; it cannot prove the final pace.
        self.launch_stage = initial < maximum

    def observe(self, status, lap, now):
        progress = status.get('progress_m')
        good = (status.get('enabled') and status.get('healthy') and not status.get('fault')
                and status.get('tracking_error_m', math.inf) < .12
                and progress is not None and math.isfinite(progress)
                and abs(status.get('pace_m_s', 0)-self.pace) < .001)
        if not good:
            self.healthy_since = None
            return None
        if self.start_progress is None:
            self.start_progress, self.start_lap = progress, lap
        if self.healthy_since is None:
            self.healthy_since = now
        if now-self.healthy_since < 1.:
            return None
        distance = progress-self.start_progress
        if self.launch_stage:
            ready = distance >= 4.
        else:
            ready = (lap-self.start_lap >= self.laps_per_stage
                     and distance >= .8*self.length*self.laps_per_stage)
        if not ready:
            return None
        if self.pace >= self.maximum:
            return 'complete'
        return min(self.maximum, self.pace+self.step)

    def accepted(self, pace, progress, lap):
        if not self.pace < pace <= min(self.maximum, self.pace+self.step)+1e-8:
            raise ValueError('unbounded or reversed pace increase')
        self.pace = pace
        self.start_progress, self.start_lap = progress, lap
        self.healthy_since = None
        self.launch_stage = False
