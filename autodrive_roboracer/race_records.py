"""Atomic lap telemetry and clean, reproducible best-lap selection (no ROS)."""

import math


def lap_state(stamp, epoch, laps, last_lap, collisions):
    return dict(stamp_s=float(stamp), epoch=int(epoch), lap_count=int(laps),
                last_lap_time_s=(float(last_lap) if math.isfinite(last_lap) else None),
                collision_count=int(collisions))


class CleanLapBest:
    """Skip the first crossing and reject faults, resets and mixed-pace laps."""

    def __init__(self):
        self.previous = None
        self.crossing_stamp = None
        self.clean = False
        self.pace = None
        self.best = None

    def observe(self, telemetry, control):
        if not telemetry:
            return None
        healthy = (control.get('enabled', False) and control.get('input_ready', False)
                   and not control.get('fault') and not control.get('localization_recovery', True)
                   and not control.get('startup_path_acquisition', False)
                   and (control.get('race_completion_mode', False)
                        or control.get('tracking_error_m', math.inf) < .15))
        pace = control.get('pace_m_s')
        next_lap_healthy = healthy
        if self.pace is not None and pace != self.pace:
            healthy = False
        self.clean &= healthy
        current = dict(telemetry)
        if self.previous is None:
            self.previous, self.pace = current, pace
            return None
        previous = self.previous
        if (current['epoch'] != previous['epoch']
                or current['lap_count'] < previous['lap_count']
                or current['collision_count'] != previous['collision_count']):
            self.previous, self.crossing_stamp, self.clean = current, None, False
            self.pace = pace
            return None
        if current['stamp_s'] <= previous['stamp_s']:
            if current['stamp_s'] < previous['stamp_s']:
                self.clean = False
            return None
        self.previous = current
        if current['lap_count'] == previous['lap_count']:
            return None
        duration = current.get('last_lap_time_s')
        elapsed = (None if self.crossing_stamp is None else
                   current['stamp_s']-self.crossing_stamp)
        valid = (current['lap_count'] == previous['lap_count']+1 and self.clean
                 and elapsed is not None and duration is not None
                 and math.isfinite(duration) and duration > 0
                 and abs(duration-elapsed) <= max(.15, .02*duration))
        self.crossing_stamp, self.clean, self.pace = current['stamp_s'], next_lap_healthy, pace
        if valid and (self.best is None or duration < self.best['lap_s']):
            self.best = dict(lap_s=duration, lap_count=current['lap_count'],
                             stamp_s=current['stamp_s'], pace_m_s=pace,
                             collision_count=current['collision_count'])
            if control.get('race_completion_mode', False):
                self.best['selection_policy'] = 'completed collision-free lap; tracking error is diagnostic'
            return dict(self.best)
        return None
