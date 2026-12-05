"""Measured-speed exploration control, independent of ROS transport."""

from dataclasses import dataclass
import math
from types import SimpleNamespace

from autodrive_roboracer.gap_controller import sanitize_ranges


def conservative_scan(scan, group=3):
    """Pool the nearest return per angular bin; skipped invalid/near beams stay blocked."""
    if group < 1:
        raise ValueError('group must be positive')
    ranges = sanitize_ranges(scan.ranges, scan.range_min, scan.range_max)
    return SimpleNamespace(
        ranges=[min(ranges[i:i + group]) for i in range(0, len(ranges) - group + 1, group)],
        angle_min=scan.angle_min + (group - 1) * scan.angle_increment / 2,
        angle_increment=scan.angle_increment * group,
        range_min=scan.range_min, range_max=scan.range_max)


@dataclass
class SpeedConfig:
    """Conservative initial limits; coasting deceleration is provisional."""

    target_speed: float = 1.5
    speed_ceiling: float = 2.
    max_throttle: float = 0.30
    kp: float = 0.06
    ki: float = 0.08
    feedforward: float = 0.04
    feedforward_offset: float = 0.008
    throttle_rise_rate: float = 0.035
    acceleration: float = 0.6
    coast_deceleration: float = 0.25
    lateral_acceleration: float = 0.5
    latency: float = 0.35
    stop_margin: float = 0.45
    wheelbase: float = 0.33
    max_steering_angle: float = 0.52
    speed_filter_time_constant: float = 0.15

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in vars(self).values()):
            raise ValueError('speed settings must be positive and finite')
        if self.max_throttle > 1 or self.target_speed > self.speed_ceiling:
            raise ValueError('mapping limits exceed conservative operating range')


class SpeedController:
    """PI with anti-windup, curvature and stopping-distance speed envelopes."""

    def __init__(self, config=None, continuous=False, throttle_fall_rate=.1,
                 braking_integral_recovery=False):
        self.config = config or SpeedConfig()
        if not math.isfinite(throttle_fall_rate) or throttle_fall_rate <= 0:
            raise ValueError('throttle fall rate must be positive and finite')
        self.continuous, self.throttle_fall_rate = continuous, throttle_fall_rate
        self.braking_integral_recovery = braking_integral_recovery
        self.reset()

    def reset(self, measured_speed=0.0):
        self.integral = 0.0
        self.reference = max(0.0, min(self.config.target_speed, measured_speed))
        self.previous_throttle = 0.0

    def step(self, speed, steering, clearance, dt, healthy=True, trust_target=False,
             envelope_target=False):
        """Return throttle and limited reference; zero throttle means coast, not brake."""
        c = self.config
        if (not healthy or not all(math.isfinite(x) for x in
                                   (speed, steering, clearance, dt))
                or not 0 < dt <= 0.25 or speed < -0.1):
            self.reset()
            return 0.0, 0.0
        distance = max(0.0, clearance - c.stop_margin - max(speed, 0) * c.latency)
        stopping = math.sqrt(2 * c.coast_deceleration * distance)
        curvature = abs(math.tan(max(-1, min(1, steering)) * c.max_steering_angle)
                        / c.wheelbase)
        corner = math.sqrt(c.lateral_acceleration / max(curvature, 1e-6))
        desired = min(c.target_speed, stopping, corner) if not trust_target else c.target_speed
        old_reference = self.reference
        self.reference = desired if trust_target else min(desired, self.reference + c.acceleration * dt)
        # The spatial envelope already budgets braking distance. Delaying a
        # falling target here spends that distance twice and can carry excess
        # speed into the bend. Only rising targets need a reachability ramp.
        if self.continuous and desired >= .05 and not (trust_target or envelope_target):
            self.reference = max(self.reference, old_reference-c.coast_deceleration*dt)
        if desired < 0.05:
            self.integral = 0.0
            self.previous_throttle = 0.0
            return 0.0, self.reference
        error = self.reference - speed
        if (self.braking_integral_recovery and envelope_target
                and error > .25 and self.integral < 0.):
            # A negative braking correction must not persist through an apex
            # undershoot. Release it over 0.2 s even when throttle slew is active;
            # retain learned steady-speed trim and all existing actuator limits.
            self.integral *= math.exp(-dt/.2)
        if not self.continuous and speed > self.reference + 0.25:
            # Retain negative correction for excessive feed-forward instead of
            # resetting it every coast interval and creating a speed limit cycle.
            self.integral = max(-3.0, min(0.0, self.integral + error * dt))
            self.previous_throttle = 0.0
            return 0.0, self.reference
        candidate = max(-3.0, min(3.0, self.integral + error * dt))
        raw = (c.feedforward_offset + c.feedforward * self.reference
               + c.kp * error + c.ki * candidate)
        limit = min(c.max_throttle, self.previous_throttle + c.throttle_rise_rate * dt)
        lower = (max(0., self.previous_throttle-self.throttle_fall_rate*dt)
                 if self.continuous else 0.)
        if envelope_target and speed > self.reference + .25:
            lower = 0.  # Permit immediate lift-off when above the safe target.
        throttle = max(lower, min(limit, raw))
        if (lower < raw < limit or (raw >= limit and error < 0)
                or (raw <= lower and error > 0)):
            self.integral = candidate
        self.previous_throttle = throttle
        return throttle, self.reference
