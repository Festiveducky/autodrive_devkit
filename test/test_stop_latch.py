"""Physics-time stopping leases and collision latching across repeated disarm requests."""

import importlib.util
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock

from autodrive_roboracer.coast_stop import CoastPathStop
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from test_track_planning import circle


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS imports')
class StopLatchTests(unittest.TestCase):
    def node(self):
        config = MPCConfig()
        return SimpleNamespace(
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10100000000)),
            config=config,
            stop_path=CoastPathStop(RacingReference(circle(), SpeedLimits()), config),
            last_tracking_stamp=10., last_tracking_time=time.monotonic(),
            last_tracking_steering=-.2, scan_time=time.monotonic(), steer_time=time.monotonic(),
            generation=1, speed_loop=Mock(), publish=Mock())

    def test_slow_simulation_retains_path_stop_despite_old_wall_tick(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = self.node()
        node.last_tracking_time -= 5.
        NMPCTrackerNode.stop(node, 'disabled by request')
        self.assertTrue(node.stopping)
        node.publish.assert_called_with(0., -.2)

    def test_later_disarm_cannot_resurrect_stopping_after_a_collision(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = self.node()
        NMPCTrackerNode.stop(node, 'collision/reset telemetry changed')
        NMPCTrackerNode.stop(node, 'disabled by request')
        self.assertFalse(node.stopping)
        self.assertIsNone(node.heartbeat_command)
        node.publish.assert_called_with(0., 0.)
