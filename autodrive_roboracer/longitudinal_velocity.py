"""Short inertial velocity bridge with delayed wheel/scan innovation gates.

No simulator truth, throttle model, or unconditional zero-wheel reset enters the
estimate. An uncorrected estimate expires; it cannot make indefinite dead reckoning
look like a measured velocity. Turning IMU motion includes the sensor lever arm;
the short turning bridge still limits uncertainty from unmeasured lateral slip.
"""
from collections import deque
import math


class LongitudinalVelocity:
    def __init__(self, maximum_speed=12., maximum_bridge=.75, trace=None):
        self.trace = trace
        self.maximum_speed, self.maximum_bridge = maximum_speed, maximum_bridge
        self.time = self.speed = self.anchor = self.acceleration = None
        self.bias, self.yaw = 0., 0.
        self.history = deque(maxlen=300)
        self.rejected_wheels = self.rejected_scans = 0
        self.reason = 'waiting for wheel/IMU initialization'
        self.last_wheel = None
        self.lost = False
        self.scan_chain = deque(maxlen=3)
        self.wheel_chain = deque(maxlen=32)
        self.imu_trace = deque(maxlen=300)
        self.last_scan_anchor = None
        self.wheel_reanchors = 0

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
        if self.trace is not None:
            self.trace(dict(stream='imu', stamp_s=stamp, acceleration=acceleration, yaw_rate=yaw_rate))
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
            else:
                # ax at the IMU 8 cm ahead of the rear axle includes -r^2*x.
                # Holding speed whenever r > .35 made acceleration out of a bend
                # invisible. Integrate through turns; the short bridge expires
                # without an independent velocity anchor.
                current_ax = ax+.08*yaw_rate*yaw_rate
                previous_ax = ((self.acceleration if self.acceleration is not None else ax)
                               +.08*self.yaw*self.yaw)
                self.speed = max(0., min(self.maximum_speed,
                    self.speed+.5*(current_ax+previous_ax)*dt))
            self._save(stamp, self.speed)
        self.time, self.acceleration, self.yaw = stamp, ax, yaw_rate
        self.imu_trace.append((stamp, ax, yaw_rate))
        return True

    def _wheel_motion_supported(self, stamp, speed):
        """Check positive encoder motion against independent straight-line IMU.

        This can recover an underestimated speed, but never a locked-wheel zero
        or a sudden spin-up. It cannot reinitialize across an IMU history gap.
        """
        if speed <= .5 or self.lost or abs(self.yaw) > .35 or self.acceleration < -.5:
            self.wheel_chain.clear()
            return False
        if self.wheel_chain:
            start, previous = self.wheel_chain[-1]
            dt = stamp-start
            samples = [(t, ax, yaw) for t, ax, yaw in self.imu_trace
                       if start-.03 <= t <= stamp+.03]
            consistent = (0 < dt <= .12 and len(samples) >= 2
                          and samples[0][0] <= start+.03 and samples[-1][0] >= stamp-.03
                          and all(abs(yaw) <= .35 for _, _, yaw in samples)
                          and all(b[0]-a[0] <= .12 for a, b in zip(samples, samples[1:])))
            if consistent:
                mean_ax = sum(ax for _, ax, _ in samples)/len(samples)
                consistent = abs(speed-previous-mean_ax*dt) <= .10+1.5*dt
            if not consistent:
                self.wheel_chain.clear()
        self.wheel_chain.append((stamp, speed))
        return len(self.wheel_chain) >= 4 and stamp-self.wheel_chain[0][0] >= .12

    def _correct(self, stamp, speed, source, corroborated=False, scan_weight=1.):
        if (not all(math.isfinite(v) for v in (stamp, speed))
                or not -.1 <= speed <= self.maximum_speed or self.time is None
                or not -.005 <= self.time-stamp <= .2):
            return False
        speed = max(0., speed)
        supported_wheel = source == 'wheel' and self._wheel_motion_supported(stamp, speed)
        # Only independently accepted, full-geometry scans call this branch.
        # A frozen turning prediction must not veto measured deceleration
        # forever. Require three consecutive, physically consistent scan speeds
        # before allowing them to replace an inconsistent inertial history.
        scan_consistent = False
        if source == 'scan':
            if self.scan_chain:
                previous_stamp, previous_speed = self.scan_chain[-1]
                dt = stamp-previous_stamp
                if not 0. < dt <= .2 or abs(speed-previous_speed) > 12.*dt+.15:
                    self.scan_chain.clear()
            self.scan_chain.append((stamp, speed))
            scan_consistent = (len(self.scan_chain) == 3
                               and stamp-self.scan_chain[0][0] >= .04)
        if self.speed is None:
            self.speed = max(0., speed+(self.time-stamp)*(self.acceleration or 0.))
            self.anchor = stamp
            if source == 'scan':
                self.last_scan_anchor = stamp
            self._save(stamp, speed)
            self._save(self.time, self.speed)
            return True
        predicted = self.at(stamp)
        if predicted is None:
            return False
        threshold = (.35 if source == 'wheel' else .6)+.1*predicted
        error = speed-predicted
        reacquire = source == 'scan' and scan_consistent and scan_weight >= .5 and (
            abs(error) > threshold or self.lost or self.estimate(self.time) is None)
        # Two time-aligned agreeing sensors outrank an old inertial prediction,
        # including in turns. The old logic discarded both as "outliers".
        reacquire = reacquire or (source == 'scan' and corroborated)
        wheel_reacquire = (supported_wheel and error > threshold
                           and (self.last_scan_anchor is None
                                or self.time-self.last_scan_anchor > .15))
        reacquire = reacquire or wheel_reacquire
        if abs(error) > threshold and not reacquire:
            if source == 'wheel':
                self.rejected_wheels += 1
            else:
                self.rejected_scans += 1
            self.reason = source+' disagrees with short inertial prediction'
            return False
        # Recovery needs independent scans or IMU-supported wheel motion.
        # A continuing false zero must not silently reanchor a moving estimate.
        expired = self.anchor is None or self.time-self.anchor > self.maximum_bridge
        if (self.lost or expired) and source == 'wheel' and not (
                wheel_reacquire or (speed < .1 and self.speed < .15)):
            return False
        gain = 1. if reacquire or (source == 'scan' and abs(self.yaw) > .35) else (
            .2 if source == 'wheel' else .35)
        if source == 'scan' and not corroborated:
            gain *= scan_weight
        correction = gain*error
        self.speed = max(0., min(self.maximum_speed, self.speed+correction))
        self.history = deque(((t, max(0., min(self.maximum_speed, v+correction)) if t >= stamp else v)
                              for t, v in self.history), maxlen=300)
        self.anchor = max(stamp, self.anchor or stamp)
        self.lost = False
        if source == 'scan' and (scan_weight >= .5 or corroborated):
            self.last_scan_anchor = stamp
        if wheel_reacquire:
            self.wheel_reanchors += 1
        self.reason = ('encoder/LiDAR agreement anchored velocity' if corroborated else
                       'IMU-supported positive wheels reacquired velocity' if wheel_reacquire else
                       'consistent full-geometry scans reacquired velocity' if reacquire
                       else 'wheel/scan anchored inertial velocity')
        return True

    def wheel(self, stamp, speed):
        if self.trace is not None:
            self.trace(dict(stream='wheel', stamp_s=stamp, speed=speed))
        # The frontend's wheel velocity averages the preceding 100 ms. Compare
        # it at its physical midpoint rather than forcing a delayed speed to now.
        accepted = self._correct(stamp-.05, speed, 'wheel')
        if math.isfinite(stamp) and math.isfinite(speed):
            self.last_wheel = stamp, speed
        return accepted

    def scan(self, stamp, speed, condition=1., wheel_speed=None):
        if self.trace is not None:
            self.trace(dict(stream='scan', stamp_s=stamp, speed=speed,
                            condition=condition, wheel_speed=wheel_speed))
        # Conditioning scales confidence; it must not switch accepted curve
        # motion off at an arbitrary boundary (e.g. condition 50 -> 51).
        corroborated = (wheel_speed is not None and math.isfinite(wheel_speed)
                        and math.isfinite(speed) and .5 < wheel_speed <= self.maximum_speed
                        and speed > .5
                        and abs(wheel_speed-speed) <= .25+.1*max(wheel_speed, speed))
        if not math.isfinite(condition) or condition <= 0:
            self.scan_chain.clear()
            self.rejected_scans += 1
            return False
        return self._correct(stamp, speed, 'scan', corroborated=corroborated,
                             scan_weight=min(1., 50./condition))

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
