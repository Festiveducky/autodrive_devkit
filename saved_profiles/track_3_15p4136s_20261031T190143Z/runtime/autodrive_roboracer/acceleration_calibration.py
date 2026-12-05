"""Bounded straight-line throttle pulse and coast policy, independent of ROS."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CalibrationConfig:
    target_speed: float = 3.
    maximum_throttle: float = .25
    throttle_rise_rate: float = .2
    settle_seconds: float = 2.
    acceleration_seconds: float = 4.
    coast_seconds: float = 8.
    minimum_start_clearance: float = 8.
    assumed_deceleration: float = 1.5
    maximum_distance: float = 7.

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('calibration settings must be positive and finite')
        if not 1. <= self.target_speed <= 4. or self.maximum_throttle > .3:
            raise ValueError('calibration is bounded to 1–4 m/s and at most 30% throttle')


def straight_clearance(ranges, angle_min, angle_increment, range_min, range_max):
    """Free distance along a 1.1 m wide tube, measured conservatively from LiDAR.

    Unknown beams in the forward half-plane block the maneuver. Infinite/no-hit
    beams cover only the sensor's finite range; side returns outside the tube
    cannot extend that range. Body front is covered by the .5 m end allowance.
    """
    if (not len(ranges) or not all(math.isfinite(v) for v in
            (angle_min, angle_increment, range_min, range_max))
            or angle_increment <= 0 or not 0 <= range_min < range_max
            or angle_min > -math.pi/2
            or angle_min+(len(ranges)-1)*angle_increment < math.pi/2):
        return 0., 0.
    forward, side = range_max-.5, range_max
    for i, raw in enumerate(ranges):
        angle = angle_min+i*angle_increment
        if abs(angle) > math.pi/2:
            continue
        if raw == math.inf:
            distance = range_max
        elif not math.isfinite(raw) or raw < range_min:
            return 0., 0.
        else:
            distance = min(raw, range_max)
        x, y = distance*math.cos(angle), distance*math.sin(angle)
        if abs(y) <= .55 and x > 0:
            forward = min(forward, x-.5)
        if x < .6:
            side = min(side, abs(y))
    return max(0., forward), side


class AccelerationCalibration:
    """Single trial: stationary settling -> limited propulsion -> zero throttle."""
    terminal = ('completed', 'aborted')

    def __init__(self, config=None):
        self.config = config or CalibrationConfig()
        self.phase, self.reason = 'waiting', 'waiting for fresh sensors and clear straight'
        self.last_stamp = self.settled_since = self.phase_since = None
        self.throttle = self.distance = self.heading_change = self.peak_speed = 0.
        self.previous_speed = 0.
        self.collision_start = self.epoch = None
        self.stopped_since = None

    def abort(self, reason):
        if self.phase not in self.terminal:
            self.phase, self.reason = 'aborted', reason
        self.throttle = 0.
        return 0.

    def coast(self, stamp, reason):
        self.phase, self.phase_since, self.reason = 'coasting', stamp, reason
        self.throttle = 0.

    def step(self, stamp, speed, forward_clearance, side_clearance, yaw_rate,
             steering, collision_count, epoch, healthy=True):
        c = self.config
        if self.phase in self.terminal:
            return 0.
        values = (stamp, speed, forward_clearance, side_clearance, yaw_rate, steering)
        if not healthy or not all(math.isfinite(v) for v in values):
            self.settled_since = None
            self.throttle = 0.
            if self.phase != 'waiting':
                return self.abort('sensor or command-ownership telemetry unavailable')
            self.last_stamp = None
            return 0.
        if speed < -.1 or collision_count < 0 or epoch < 0:
            return self.abort('invalid motion or counters')
        if self.epoch is None:
            self.epoch, self.collision_start = epoch, collision_count
        if epoch != self.epoch or collision_count != self.collision_start:
            return self.abort('simulator reset or collision detected')
        dt = 0. if self.last_stamp is None else stamp-self.last_stamp
        if dt < -1e-6:
            return self.abort('simulation clock reversed')
        if self.last_stamp is not None and dt <= 1e-6:
            return self.throttle
        self.last_stamp = stamp
        if dt > .25:
            return self.abort('simulation-time sensor gap')
        self.peak_speed = max(self.peak_speed, speed)
        if self.phase != 'waiting':
            self.distance += max(speed, self.previous_speed, 0.)*dt
            self.heading_change += yaw_rate*dt
        self.previous_speed = speed
        if abs(yaw_rate) > .2 or abs(steering) > .04 or abs(self.heading_change) > .08:
            if self.phase != 'waiting':
                return self.abort('car is turning; trial requires a straight')
            self.settled_since = None
            self.reason = 'waiting for straight steering and stationary car'
            return 0.
        if self.phase == 'waiting':
            if speed > .1 or side_clearance < .35 or forward_clearance < c.minimum_start_clearance:
                self.settled_since = None
                self.reason = 'position stationary on a straight with at least 8 m clear ahead'
                return 0.
            if self.settled_since is None:
                self.settled_since = stamp
            if stamp-self.settled_since < c.settle_seconds:
                self.reason = 'recording stationary baseline'
                return 0.
            self.phase, self.phase_since = 'accelerating', stamp
            self.reason = 'bounded acceleration pulse'
        if side_clearance < .3 or forward_clearance < .5:
            return self.abort('clearance gate; throttle released')
        stopping = speed*speed/(2*c.assumed_deceleration)+.4*speed+1.
        if self.phase == 'accelerating':
            if speed >= c.target_speed:
                self.coast(stamp, 'target speed reached; throttle released')
            elif forward_clearance <= stopping or self.distance >= c.maximum_distance:
                self.coast(stamp, 'clearance or travel limit; throttle released early')
            elif stamp-self.phase_since >= c.acceleration_seconds:
                self.coast(stamp, 'pulse time limit; throttle released')
            else:
                self.throttle = min(c.maximum_throttle, self.throttle+c.throttle_rise_rate*dt)
        if self.phase == 'coasting':
            self.throttle = 0.
            if speed < .1:
                if self.stopped_since is None:
                    self.stopped_since = stamp
                if stamp-self.stopped_since >= 1.:
                    self.phase, self.reason = 'completed', 'coast recorded; car stationary'
            else:
                self.stopped_since = None
            if self.phase != 'completed' and stamp-self.phase_since > c.coast_seconds:
                return self.abort('coast timeout; throttle remains zero')
        return self.throttle
