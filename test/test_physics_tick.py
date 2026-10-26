"""Duplicate simulation timer calls must not reset a moving car's speed target."""

import importlib.util
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from autodrive_roboracer.mapping_controller import SpeedController, SpeedConfig


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS controller imports')
class PhysicsTickTests(unittest.TestCase):
    def test_duplicate_time_does_not_zero_throttle_or_advance_steering(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        loop = SpeedController(SpeedConfig(target_speed=4., speed_ceiling=12.))
        loop.reference, loop.previous_throttle, loop.integral = 4., .16, .1
        node = SimpleNamespace(
            last_physics_tick=10., duplicate_physics_ticks=0,
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10000000000)),
            speed_loop=loop, previous_command=[4., .18], heartbeat_command=(.16, .35),
            worker=Mock(), publish=Mock(), flush_steering_feedback=Mock())
        for _ in range(3):
            NMPCTrackerNode.tick(node)
        self.assertEqual(loop.reference, 4.)
        self.assertEqual(loop.previous_throttle, .16)
        self.assertEqual(loop.integral, .1)
        self.assertEqual(node.previous_command, [4., .18])
        self.assertEqual(node.heartbeat_command, (.16, .35))
        self.assertEqual(node.duplicate_physics_ticks, 3)
        node.publish.assert_not_called()
        node.worker.poll.assert_not_called()

    def test_reversed_clock_stops_instead_of_reusing_old_epoch(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = SimpleNamespace(last_physics_tick=10., stop=Mock(),
                               get_clock=lambda: SimpleNamespace(
                                   now=lambda: SimpleNamespace(nanoseconds=1000000000)))
        NMPCTrackerNode.tick(node)
        node.stop.assert_called_once()
        self.assertIn('clock reset', node.stop.call_args.args[0])
