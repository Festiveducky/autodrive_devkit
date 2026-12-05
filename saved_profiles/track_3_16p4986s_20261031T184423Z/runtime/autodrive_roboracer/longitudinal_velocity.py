"""Short inertial velocity bridge with delayed wheel/scan innovation gates.

No simulator truth, throttle model, or unconditional zero-wheel reset enters the
estimate. An uncorrected estimate expires; it cannot make indefinite dead reckoning
look like a measured velocity. Inertial bridging is restricted to near-straight
motion because longitudinal accelerometer compensation in tire slip is untested.
"""
from collections import deque
import math


class LongitudinalVelocity:
    def __init__(self, maximum_speed=12., maximum_bridge=.75):
        self.maximum_speed, self.maximum_bridge = maximum_speed, maximum_bridge
        self.time = self.speed = self.anchor = self.acceleration = None
        self.bias, self.yaw = 0., 0.
        self.history = deque(maxlen=300)
        self.rejected_wheels = self.rejected_scans = 0
        self.reason = 'waiting for wheel/IMU initialization'
        self.last_wheel = None
        self.lost = False

    def _save(self, t, speed):
        if self.history and t == self.history[-1][0]:
            self.history[-1] = (t, speed)
        elif not self.history or t > self.history[-1][0]:
            self.history.append((t, speed))

    def at(self, stamp):
        previous = None
        for t, speed in self.history:
            if t == stamp:
                return speed
            if t > stamp:
                if previous is None:
                    return None
                a, v = previous
                return v+(speed-v)*(stamp-a)/(t-a)
            previous = t, speed
        return None

    def imu(self, stamp, acceleration, yaw_rate):
        if (not all(math.isfinite(v) for v in (stamp, acceleration, yaw_rate))
                or abs(acceleration) > 15. or abs(yaw_rate) > 6.):
            self.lost = True
            self.reason = 'invalid longitudinal IMU'
            return False
        if self.time is not None and stamp <= self.time:
            return False
        if (self.last_wheel is not None and 0 <= stamp-self.last_wheel[0] < .15
                and abs(self.last_wheel[1]) < .08 and abs(acceleration) < .25
                and abs(yaw_rate) < .15 and (self.speed is None or self.speed < .15)):
            self.bias += .02*(acceleration-self.bias)
        ax = acceleration-self.bias
        if self.time is not None and self.speed is not None:
            dt = stamp-self.time
            if dt > .15:
                self.lost = True
                self.reason = 'IMU history gap'
            elif abs(yaw_rate) <= .35 and abs(self.yaw) <= .35:
                self.speed = max(0., min(self.maximum_speed,
                    self.speed+.5*(ax+(self.acceleration if self.acceleration is not None else ax))*dt))
            self._save(stamp, self.speed)
        self.time, self.acceleration, self.yaw = stamp, ax, yaw_rate
        return True

    def _correct(self, stamp, speed, source):
        if (not all(math.isfinite(v) for v in (stamp, speed))
                or not -.1 <= speed <= self.maximum_speed or self.time is None
                or not -.005 <= self.time-stamp <= .2):
            return False
        speed = max(0., speed)
        if self.speed is None:
            self.speed = max(0., speed+(self.time-stamp)*(self.acceleration or 0.))
            self.anchor = stamp
            self._save(stamp, speed)
            self._save(self.time, self.speed)
            return True
        predicted = self.at(stamp)
        if predicted is None:
            return False
        threshold = (.35 if source == 'wheel' else .6)+.1*predicted
        error = speed-predicted
        if abs(error) > threshold:
            if source == 'wheel':
                self.rejected_wheels += 1
            else:
                self.rejected_scans += 1
            self.reason = source+' disagrees with short inertial prediction'
            return False
        # A gap or expired bridge requires an independent scan, or wheel/IMU
        # agreement at rest. A continuing false zero must not silently reanchor.
        expired = self.anchor is None or self.time-self.anchor > self.maximum_bridge
        if (self.lost or expired) and source == 'wheel' and not (speed < .1 and self.speed < .15):
            return False
        correction = (.2 if source == 'wheel' else .35)*error
        self.speed = max(0., min(self.maximum_speed, self.speed+correction))
        self.history = deque(((t, max(0., min(self.maximum_speed, v+correction)) if t >= stamp else v)
                              for t, v in self.history), maxlen=300)
        self.anchor = max(stamp, self.anchor or stamp)
        self.lost = False
        self.reason = 'wheel/scan anchored inertial velocity'
        return True

    def wheel(self, stamp, speed):
        # The frontend's wheel velocity averages the preceding 100 ms. Compare
        # it at its physical midpoint rather than forcing a delayed speed to now.
        accepted = self._correct(stamp-.05, speed, 'wheel')
        if math.isfinite(stamp) and math.isfinite(speed):
            self.last_wheel = stamp, speed
        return accepted

    def scan(self, stamp, speed):
        return self._correct(stamp, speed, 'scan')

    def estimate(self, now):
        if self.time is None or self.speed is None or self.anchor is None or self.lost:
            return None
        bridge = self.maximum_bridge if abs(self.yaw) <= .35 else .15
        if not -.005 <= now-self.time <= .12 or not -.005 <= now-self.anchor <= bridge:
            return None
        speed = max(0., min(self.maximum_speed,
            self.speed+max(0., now-self.time)*(self.acceleration or 0.)))
        age = max(0., now-self.anchor)
        return dict(speed=speed, variance=(.08+.4*age)**2, anchor_age_s=age,
                    source='imu_bridge' if age > .15 else 'wheel_scan_imu')

    def displacement(self, start, end):
        # Scan callbacks are intentionally queued behind same-packet IMU/wheels.
        # Integrate their historical interval using the currently available
        # bounded estimate, rather than requiring the IMU to stop at scan time.
        if (self.time is None or self.estimate(self.time) is None or end <= start
                or not -.005 <= self.time-end <= .2):
            return None
        a, b = self.at(start), self.at(end)
        if a is None or b is None:
            return None
        samples = [(start, a)]+[(t, v) for t, v in self.history if start < t < end]+[(end, b)]
        return sum(.5*(v+w)*(u-t) for (t, v), (u, w) in zip(samples, samples[1:]))
