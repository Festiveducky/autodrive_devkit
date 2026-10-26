"""Zero-throttle stopping along the validated path rather than straightening mid-corner."""

import numpy as np

from autodrive_roboracer.geometric_tracker import GeometricTracker


class CoastPathStop:
    def __init__(self, route, config, feedforward=False, feedforward_multiplier=1.,
                 speed_lookahead=.35):
        self.tracker = GeometricTracker(
            route, config, curvature_feedforward=feedforward,
            feedforward_preview=config.actuator_delay+config.steering_time_constant,
            feedforward_multiplier=feedforward_multiplier, speed_lookahead=speed_lookahead)
        self.route, self.config = route, config
        self.active = False
        self.started = self.last_valid = None
        self.delta = 0.

    def begin(self, now, delta):
        if not self.active:
            self.started = self.last_valid = now
            self.delta = float(delta)
            self.active = True

    def cancel(self):
        self.active = False
        self.delta = 0.

    def step(self, state, now, generation):
        if not self.active:
            return 0.
        if not 0 <= now-self.started <= 3. or state[3] < .15:
            self.cancel()
            return 0.
        rear = state[:2]-self.config.lr*np.array([np.cos(state[2]), np.sin(state[2])])
        phase, error, heading_error = self.route.project(rear, state[2])
        if error > .65 or abs(heading_error) > 1.2:
            raise ValueError('stopping pose inconsistent with saved path')
        point, heading, curvature, _ = self.route.at(phase)
        self.tracker.submit(state, [0., self.delta],
                            np.array([[*point, heading, 0., curvature]]), generation,
                            steering_dt=min(now-self.last_valid, self.config.sensor_timeout))
        result = self.tracker.poll()
        if not result['valid']:
            raise ValueError('stopping steering unavailable')
        self.delta = float(result['command'][1])
        self.last_valid = now
        return self.delta

    def hold(self, now, fresh_motion):
        if (not self.active or not fresh_motion or self.last_valid is None
                or not 0 <= now-self.last_valid <= .25
                or not 0 <= now-self.started <= 3.):
            self.cancel()
        return self.delta
