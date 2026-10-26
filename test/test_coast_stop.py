"""A zero-throttle request must not send a rolling car straight out of a corner."""

import math
import unittest

import numpy as np

from autodrive_roboracer.coast_stop import CoastPathStop
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from test_track_planning import circle


class CoastStopTests(unittest.TestCase):
    def test_follows_circle_while_decelerating_then_centers_at_rest(self):
        route = RacingReference(circle(), SpeedLimits(maximum=4.))
        config = MPCConfig()
        stop = CoastPathStop(route, config)
        rear, yaw, speed = np.array([8., 5.]), -math.pi/2, 4.
        delta = -math.atan(.33/3.)
        stop.begin(1., delta)
        errors = []
        for index in range(40):
            now = 1.+index*.05
            state = np.r_[rear+.165*np.array([math.cos(yaw), math.sin(yaw)]),
                          yaw, speed, 0., speed*math.tan(delta)/.33, delta]
            delta = stop.step(state, now, 1)
            if speed > 1.:
                self.assertLess(delta, -.05)
            rate = speed*math.tan(delta)/.33
            rear += .05*speed*np.array([math.cos(yaw+.025*rate), math.sin(yaw+.025*rate)])
            yaw += .05*rate
            speed = max(0., speed-.15)
            errors.append(route.project(rear, yaw)[1])
        self.assertLess(max(errors), .05)
        self.assertFalse(stop.active)
        self.assertEqual(delta, 0.)

    def test_repeated_stop_request_does_not_extend_unknown_motion_lease(self):
        route = RacingReference(circle(), SpeedLimits())
        stop = CoastPathStop(route, MPCConfig())
        stop.begin(1., -.1)
        stop.begin(1.2, -.3)
        self.assertEqual(stop.started, 1.)
        self.assertEqual(stop.hold(1.2, True), -.1)
        self.assertEqual(stop.hold(1.3, True), 0.)
        self.assertFalse(stop.active)
