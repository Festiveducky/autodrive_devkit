"""Steering acquisition time is preserved when a packet arrives before /clock."""

from collections import deque
import importlib.util
from types import SimpleNamespace
import unittest

from autodrive_roboracer.local_odometry import TimedBuffer
from autodrive_roboracer.nonlinear_mpc import MPCConfig


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS messages')
class SteeringTimingTests(unittest.TestCase):
    def test_future_packet_waits_for_clock_and_legacy_cannot_retime_feedback(self):
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float32
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        clock = SimpleNamespace(nanoseconds=1000000000)
        node = SimpleNamespace(config=MPCConfig(), steering_samples=TimedBuffer(),
                               pending_steering=deque(), stamped_steering_seen=False,
                               get_clock=lambda: SimpleNamespace(now=lambda: clock))
        node.flush_steering_feedback = lambda now: (
            NMPCTrackerNode.flush_steering_feedback(node, now))
        m = JointState()
        m.header.frame_id, m.header.stamp.sec = 'roboracer_1', 1
        m.header.stamp.nanosec = 100000000
        m.name, m.position = ['steering'], [.2]
        NMPCTrackerNode.on_stamped_steering(node, m)
        self.assertFalse(node.steering_samples.samples)
        self.assertEqual(len(node.pending_steering), 1)
        clock.nanoseconds = 1100000000
        node.flush_steering_feedback(1.1)
        self.assertEqual(node.steering_samples.samples[-1][0], 1.1)
        self.assertAlmostEqual(node.steer, .194)
        NMPCTrackerNode.on_steering(node, Float32(data=.5))
        self.assertAlmostEqual(node.steer, .194)
        m.position = [float('nan')]
        NMPCTrackerNode.on_stamped_steering(node, m)
        self.assertEqual(len(node.steering_samples.samples), 1)
