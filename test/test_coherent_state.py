"""Coherent scan-pose propagation and rejection of stale/missing measurements."""

import math
import importlib.util
from types import SimpleNamespace
import unittest

import numpy as np

from autodrive_roboracer.coherent_state import propagate_map_pose
from autodrive_roboracer.local_odometry import TimedBuffer
from autodrive_roboracer.nonlinear_mpc import MPCConfig


class CoherentStateTests(unittest.TestCase):
    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_health_accepts_only_fresh_bounded_motion_during_wheel_rejection(self):
        from unittest.mock import patch
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        motion = TimedBuffer()
        motion.add(1., 1.4)
        node = SimpleNamespace(config=MPCConfig(), state_source='map_pose',
            scan_time=10., steer_time=10., odom_time=10., map_time=10., wheel_time=8.,
            health_time=10., health=dict(tracking_valid=False, motion_prediction_valid=True),
            map_health=dict(tracking_valid=True, mode='localization'), maximum_pose_age=.9,
            map_pose=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0))),
            longitudinal_samples=motion, use_imu_speed_observer=True,
            fused_speed_samples=TimedBuffer(), ground_speed_samples=TimedBuffer(),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1100000000)))
        with patch('autodrive_roboracer.nmpc_tracker_node.time.monotonic', return_value=10.1):
            self.assertIsNone(NMPCTrackerNode.input_health(node))
            node.longitudinal_samples = TimedBuffer()
            self.assertEqual(NMPCTrackerNode.input_health(node), 'bounded longitudinal velocity unavailable')

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_observer_keeps_measured_overspeed_above_a_low_command_ceiling(self):
        from geometry_msgs.msg import TwistWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = TwistWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'roboracer_1', 1
        message.twist.twist.linear.x = 3.3
        message.twist.covariance[0] = .1
        node = SimpleNamespace(use_imu_speed_observer=True, config=MPCConfig(maximum_speed=3.),
                               longitudinal_samples=TimedBuffer())
        NMPCTrackerNode.on_longitudinal_speed(node, message)
        self.assertAlmostEqual(float(node.longitudinal_samples.samples[-1][1]), 3.3)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_imu_bridge_propagates_pose_while_raw_wheels_report_zero(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = PoseWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'map', 1
        message.pose.pose.orientation.w = 1.
        wheels, motion, steering = TimedBuffer(), TimedBuffer(), TimedBuffer()
        for t in (.9, 1., 1.1, 1.2):
            wheels.add(t, 0.)
            motion.add(t, 1.4)
            steering.add(t, 0.)
        node = SimpleNamespace(map_pose=message, config=MPCConfig(), wheel_samples=wheels,
            use_imu_speed_observer=True, longitudinal_samples=motion,
            steering_samples=steering, command_history=[], pose_values=NMPCTrackerNode.pose_values,
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1200000000)))
        state = NMPCTrackerNode.matched_state(node)
        self.assertAlmostEqual(state[3], 1.4)
        self.assertAlmostEqual(state[0]-.165, .28)
        self.assertEqual(node.motion_source, 'wheel_scan_imu')
        node.longitudinal_samples = TimedBuffer()
        with self.assertRaises(ValueError):
            NMPCTrackerNode.matched_state(node)  # Never fall back to false raw zero.

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_controller_preserves_scan_pose_frame_and_rear_to_com_conversion(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = PoseWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'map', 1
        message.pose.pose.position.x, message.pose.pose.position.y = 2., 3.
        message.pose.pose.orientation.w = 1.
        wheels, steering = TimedBuffer(), TimedBuffer()
        for t in [.9, 1., 1.04]:
            wheels.add(t, 2.)
            steering.add(t, .1)
        stub = SimpleNamespace(map_pose=message, config=MPCConfig(), wheel_samples=wheels,
                               steering_samples=steering, command_history=[],
                               pose_values=NMPCTrackerNode.pose_values,
                               get_clock=lambda: SimpleNamespace(
                                   now=lambda: SimpleNamespace(nanoseconds=1050000000)))
        state = NMPCTrackerNode.matched_state(stub)
        radius = .33/math.tan(.1)
        yaw = 2./radius*.05
        expected_rear = np.array([2.+radius*math.sin(yaw), 3.+radius*(1-math.cos(yaw))])
        expected_com = expected_rear+.165*np.array([math.cos(yaw), math.sin(yaw)])
        np.testing.assert_allclose(state[:2], expected_com, atol=1e-6)
        self.assertAlmostEqual(state[2], yaw)
        self.assertEqual(stub.observed_map_pose, [2., 3., 0.])

    def test_measured_circle_propagation_and_fractional_last_step(self):
        wheels, steering = TimedBuffer(), TimedBuffer()
        for t in [.9, 1., 1.03]:
            wheels.add(t, 2.)
            steering.add(t, .2)
        config = MPCConfig()
        pose = np.zeros(3)
        result, speed, rate, delta = propagate_map_pose(
            pose, 1., 1.037, wheels, steering, [], config)
        radius = .33/math.tan(.2)
        yaw = 2./radius*.037
        np.testing.assert_allclose(result, [radius*math.sin(yaw),
                                            radius*(1-math.cos(yaw)), yaw], atol=1e-6)
        np.testing.assert_array_equal(pose, np.zeros(3))
        self.assertEqual(speed, 2.)
        self.assertEqual(delta, .2)
        self.assertAlmostEqual(rate, 2*math.tan(.2)/.33)

    def test_stale_map_or_missing_motion_is_rejected(self):
        samples = TimedBuffer()
        samples.add(1., 0.)
        for stamp, now in [(1., 1.5), (1.1, 1.)]:
            with self.assertRaises(ValueError):
                propagate_map_pose(np.zeros(3), stamp, now, samples, samples, [], MPCConfig())
        with self.assertRaises(ValueError):
            propagate_map_pose(np.zeros(3), 1., 1.1, TimedBuffer(), samples, [], MPCConfig())

    def test_rejected_map_update_can_be_bridged_with_fresh_measured_motion(self):
        wheels, steering = TimedBuffer(), TimedBuffer()
        for t in np.arange(.9, 1.71, .05):
            wheels.add(float(t), 2.)
            steering.add(float(t), .1)
        pose, speed, _, _ = propagate_map_pose(
            np.zeros(3), 1., 1.7, wheels, steering, [], MPCConfig(), maximum_pose_age=.9)
        self.assertEqual(speed, 2.)
        self.assertGreater(pose[0], 1.3)
        with self.assertRaises(ValueError):
            propagate_map_pose(np.zeros(3), 1., 2., wheels, steering, [], MPCConfig(),
                               maximum_pose_age=.9)
        # Extending the map prediction does not extend sensor-data freshness.
        old = TimedBuffer()
        old.add(1., 2.)
        with self.assertRaises(ValueError):
            propagate_map_pose(np.zeros(3), 1., 1.7, old, steering, [], MPCConfig(),
                               maximum_pose_age=.9)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_controller_uses_fused_motion_during_wheel_stream_rejection(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = PoseWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'map', 1
        message.pose.pose.orientation.w = 1.
        wheels, fused, steering = TimedBuffer(), TimedBuffer(), TimedBuffer()
        wheels.add(1., 2.)
        for t in np.arange(.9, 1.71, .05):
            fused.add(float(t), 2.)
            steering.add(float(t), .1)
        stub = SimpleNamespace(map_pose=message, config=MPCConfig(), wheel_samples=wheels,
                               fused_speed_samples=fused, maximum_pose_age=.9,
                               steering_samples=steering, command_history=[],
                               pose_values=NMPCTrackerNode.pose_values,
                               get_clock=lambda: SimpleNamespace(
                                   now=lambda: SimpleNamespace(nanoseconds=1700000000)))
        state = NMPCTrackerNode.matched_state(stub)
        self.assertEqual(stub.motion_source, 'filtered_odometry')
        self.assertTrue(stub.recovering)
        self.assertGreater(stub.pose_uncertainty, .06)
        self.assertEqual(state[3], 2.)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_locked_wheels_do_not_hide_independent_ground_motion_while_stopping(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = PoseWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'map', 1
        message.pose.pose.orientation.w = 1.
        wheels, ground, steering = TimedBuffer(), TimedBuffer(), TimedBuffer()
        for stamp in (.9, 1., 1.1, 1.2):
            wheels.add(stamp, 0.)
            ground.add(stamp, .9)
            steering.add(stamp, .1)
        stub = SimpleNamespace(map_pose=message, config=MPCConfig(), wheel_samples=wheels,
                               ground_speed_samples=ground, stopping=True,
                               steering_samples=steering, command_history=[],
                               pose_values=NMPCTrackerNode.pose_values,
                               get_clock=lambda: SimpleNamespace(
                                   now=lambda: SimpleNamespace(nanoseconds=1200000000)))
        state = NMPCTrackerNode.matched_state(stub)
        self.assertEqual(stub.motion_source, 'scan_ground_speed')
        self.assertEqual(state[3], .9)
        self.assertGreater(state[0], .165)

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS message classes')
    def test_low_scan_speed_cannot_override_fresh_moving_wheels(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        message = PoseWithCovarianceStamped()
        message.header.frame_id, message.header.stamp.sec = 'map', 1
        message.pose.pose.orientation.w = 1.
        wheels, ground, steering = TimedBuffer(), TimedBuffer(), TimedBuffer()
        for stamp in (.9, 1., 1.1, 1.2):
            wheels.add(stamp, 5.)
            ground.add(stamp, 2.7)
            steering.add(stamp, .1)
        node = SimpleNamespace(map_pose=message, config=MPCConfig(), wheel_samples=wheels,
                               ground_speed_samples=ground, stopping=False,
                               steering_samples=steering, command_history=[],
                               pose_values=NMPCTrackerNode.pose_values,
                               get_clock=lambda: SimpleNamespace(
                                   now=lambda: SimpleNamespace(nanoseconds=1200000000)))
        state = NMPCTrackerNode.matched_state(node)
        self.assertEqual(node.motion_source, 'wheel')
        self.assertEqual(state[3], 5.)
        # A 200 ms wheel sample still satisfies the configured 300 ms timeout.
        # The former hidden 150 ms source-switch threshold selected the false
        # scan low even though propagation explicitly accepted these wheels.
        wheels.samples.pop()
        wheels.samples.pop()
        state = NMPCTrackerNode.matched_state(node)
        self.assertEqual(node.motion_source, 'wheel')
        self.assertEqual(state[3], 5.)
        node.stopping = True
        state = NMPCTrackerNode.matched_state(node)
        self.assertEqual(node.motion_source, 'scan_ground_speed')
        self.assertEqual(state[3], 2.7)

    def test_measured_yaw_prevents_invented_turn_under_slip(self):
        wheels, steering, gyro = TimedBuffer(), TimedBuffer(), TimedBuffer()
        for stamp in np.arange(.9, 1.201, .02):
            wheels.add(stamp, 4.)
            steering.add(stamp, .2)
            gyro.add(stamp, .8)
        args = (np.zeros(3), 1., 1.2, wheels, steering, [], MPCConfig())
        measured, _, rate, _ = propagate_map_pose(*args, yaw_samples=gyro)
        kinematic, _, _, _ = propagate_map_pose(*args)
        self.assertAlmostEqual(measured[2], .16)
        self.assertAlmostEqual(rate, .8)
        self.assertGreater(kinematic[2], .45)
        # An old or future-stamped gyro must not replace the bounded fallback.
        for stamp in (.9, 1.4):
            unavailable = TimedBuffer()
            unavailable.add(stamp, 0.)
            fallback, _, _, _ = propagate_map_pose(*args, yaw_samples=unavailable)
            np.testing.assert_allclose(fallback, kinematic)

    def test_missing_interval_and_future_samples_are_not_treated_as_measurements(self):
        for times in [[.9, 1.5], [1.4, 1.6]]:
            wheels, steering = TimedBuffer(), TimedBuffer()
            for t in times:
                wheels.add(t, 2.)
                steering.add(t, .1)
            with self.assertRaises(ValueError):
                propagate_map_pose(np.zeros(3), 1.4, 1.5, wheels, steering, [], MPCConfig())
