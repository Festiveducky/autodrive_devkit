"""Track a planned velocity trajectory with an identified longitudinal response.

The vehicle has strong lift-off braking. A velocity-only throttle PI can saturate
that braking and undershoot an apex. Inverting the measured, saturating response
provides partial throttle for planned deceleration, then maintenance throttle at
the apex. This is a vehicle-response approximation, not an exact Unity model.
"""
import math


class RacingSpeedController:
    def __init__(self, config, drive_gain=274., hold_offset=.006, hold_slope=.0388,
                 acceleration_limit=3.5, deceleration_limit=7.2,
                 velocity_gain=6., integral_gain=2.):
        if any(not math.isfinite(v) or v <= 0 for v in (
                drive_gain, hold_offset, hold_slope, acceleration_limit,
                deceleration_limit, velocity_gain, integral_gain)):
            raise ValueError('invalid identified longitudinal response')
        self.config = config
        self.drive_gain, self.hold_offset, self.hold_slope = drive_gain, hold_offset, hold_slope
        self.up, self.down = acceleration_limit, deceleration_limit
        self.velocity_gain, self.integral_gain = velocity_gain, integral_gain
        self.reset()

    def reset(self, measured_speed=0.):
        self.integral = self.previous_throttle = 0.
        self.reference = max(0., measured_speed)
        self.requested_acceleration = self.feedforward_acceleration = 0.

    def step(self, speed, steering, clearance, dt, healthy=True, trust_target=False,
             envelope_target=False, trajectory_acceleration=0., lateral_acceleration=0.):
        if (not healthy or not all(math.isfinite(v) for v in
                (speed, steering, clearance, dt, trajectory_acceleration, lateral_acceleration))
                or not 0 < dt <= .25 or speed < -.1):
            self.reset()
            return 0., 0.
        c = self.config
        self.reference = max(0., min(c.speed_ceiling, c.target_speed))
        if self.reference < .05:
            self.reset()
            return 0., 0.
        error = self.reference-speed
        candidate = max(-2., min(2., self.integral+error*dt))
        self.feedforward_acceleration = max(-c.coast_deceleration,
                                             min(c.acceleration, trajectory_acceleration))
        # Reserve forward acceleration while the tires are working near the
        # cornering budget. This requests maintenance throttle, never a stop.
        fraction = min(1., abs(lateral_acceleration)/c.lateral_acceleration)
        positive_limit = min(.98*self.up, c.acceleration*math.sqrt(max(0.,1-fraction*fraction)))
        self.feedforward_acceleration = min(self.feedforward_acceleration, positive_limit)
        raw_acceleration = (self.feedforward_acceleration+self.velocity_gain*error
                            +self.integral_gain*candidate)
        # Stay inside the measured response's invertible saturation, rather
        # than demanding an infinite throttle correction at its asymptote.
        acceleration = max(-.98*self.down, min(positive_limit, raw_acceleration))
        self.requested_acceleration = acceleration
        bound = self.up if acceleration >= 0 else self.down
        motor_offset = bound*math.atanh(acceleration/bound)/self.drive_gain
        raw_throttle = self.hold_offset+self.hold_slope*max(0., speed)+motor_offset
        upper = min(c.max_throttle, self.previous_throttle+c.throttle_rise_rate*dt)
        throttle = max(0., min(upper, raw_throttle))
        if ((-.98*self.down < raw_acceleration < positive_limit and 0 < raw_throttle < upper)
                or (raw_acceleration >= positive_limit and error < 0)
                or (raw_acceleration <= -.98*self.down and error > 0)):
            self.integral = candidate
        self.previous_throttle = throttle
        return throttle, self.reference
