"""Repeated scans must not erase independently measured encoder displacement."""

import importlib.util
from types import SimpleNamespace
import unittest

import numpy as np

from autodrive_roboracer.local_odometry import EncoderScale, WheelTracker, TimedBuffer


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS imports')
class MotionPriorTests(unittest.TestCase):
    def test_inertial_prediction_seeds_icp_when_wheels_lock(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        from autodrive_roboracer.longitudinal_velocity import LongitudinalVelocity
        state = self.state(distance=0.)
        state.use_observer = True
        state.longitudinal = LongitudinalVelocity()
        state.longitudinal.imu(9.95, 0., 0.)
        state.longitudinal.wheel(10., 2.)
        for t in np.arange(10., 10.151, .025):
            state.longitudinal.imu(float(t), -2., 0.)
        prior = LocalOdometryNode.motion_prior(state, 10., 10.1, prefer_wheels=True)
        self.assertGreater(prior[0], .16)
        self.assertLess(prior[0], .21)

    def state(self, distance=.38):
        wheels = WheelTracker()
        for side in ('left', 'right'):
            wheels.observe(side, 10., 0.)
            wheels.observe(side, 10.135, distance/.06)
        return SimpleNamespace(wheels=wheels, scale=EncoderScale(.06),
                               velocity=np.zeros(3), max_speed=8.)

    def test_zero_scan_speed_does_not_remove_measured_motion(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        state = self.state()
        prior = LocalOdometryNode.motion_prior(state, 10., 10.135)
        np.testing.assert_allclose(prior, [.38, 0, 0])
        np.testing.assert_array_equal(state.velocity, np.zeros(3))

    def test_missing_or_unbracketed_encoder_uses_uncertain_motion_prediction(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        state = self.state()
        state.velocity = np.array([2., .1, .2])
        for start, end in [(9.99, 10.1), (10., 10.14)]:
            np.testing.assert_allclose(LocalOdometryNode.motion_prior(state, start, end),
                                       state.velocity*(end-start))
        state.scale.scale = None
        np.testing.assert_allclose(LocalOdometryNode.motion_prior(state, 10., 10.135),
                                   state.velocity*.135)

    def test_implausible_wheel_jump_cannot_seed_icp(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        state = self.state(distance=3.)
        np.testing.assert_array_equal(LocalOdometryNode.motion_prior(state, 10., 10.135),
                                      np.zeros(3))

    def test_rate_spike_does_not_override_consistent_recent_displacement(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        state = self.state(distance=.695)
        state.velocity = np.array([7.5, 0., -2.08])
        state.scan_poses = TimedBuffer()
        for stamp in np.linspace(9.8, 10., 9):
            state.scan_poses.add(float(stamp), [2.5*(stamp-9.8), 0., 0.])
        prior = LocalOdometryNode.motion_prior(state, 10., 10.135)
        np.testing.assert_allclose(prior, [2.5*.135, 0., 0.], atol=1e-10)

    def test_partial_geometry_cannot_keep_moving_after_wheels_stop(self):
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        state = self.state(distance=0.)
        state.velocity = np.array([1.6, 0., 0.])
        state.scan_poses = TimedBuffer()
        for stamp in np.linspace(9.8, 10., 9):
            state.scan_poses.add(float(stamp), [1.6*(stamp-9.8), 0., 0.])
        prior = LocalOdometryNode.motion_prior(state, 10., 10.135, prefer_wheels=True)
        np.testing.assert_array_equal(prior, np.zeros(3))
