"""Wall-time leases stay refreshed without advancing a slow physics model."""

import importlib.util
import json
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS messages')
class ControlHeartbeatTests(unittest.TestCase):
    def test_slow_simulation_keeps_command_but_stale_inputs_or_physics_expire_it(self):
        from autodrive_roboracer.nmpc_tracker_node import NMPCTrackerNode
        node = SimpleNamespace(
            enabled=True, heartbeat_command=(.12, -.2), heartbeat_stamp=1.,
            scan_time=time.monotonic(), steer_time=time.monotonic(),
            config=SimpleNamespace(sensor_timeout=.3),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1020000000)),
            throttle_pub=Mock(), steer_pub=Mock(), status_pub=Mock(),
            fault=None,
            last_status={'healthy': True, 'reason': 'tracking', 'fault': 'disabled by request'})
        NMPCTrackerNode.heartbeat(node)
        self.assertAlmostEqual(node.throttle_pub.publish.call_args.args[0].data, .12)
        self.assertAlmostEqual(node.steer_pub.publish.call_args.args[0].data, -.2)
        self.assertIsNone(json.loads(node.status_pub.publish.call_args.args[0].data)['fault'])
        node.scan_time -= 1.
        NMPCTrackerNode.heartbeat(node)
        self.assertEqual(node.throttle_pub.publish.call_args.args[0].data, 0.)
        status = json.loads(node.status_pub.publish.call_args.args[0].data)
        self.assertFalse(status['healthy'])
        node.scan_time = time.monotonic()
        node.heartbeat_stamp = .5
        NMPCTrackerNode.heartbeat(node)
        self.assertEqual(node.throttle_pub.publish.call_args.args[0].data, 0.)
        node.heartbeat_stamp, node.enabled = 1., False
        NMPCTrackerNode.heartbeat(node)
        self.assertEqual(node.throttle_pub.publish.call_args.args[0].data, 0.)
        node.stopping = True
        node.heartbeat_command = (0., -.2)
        NMPCTrackerNode.heartbeat(node)
        self.assertEqual(node.throttle_pub.publish.call_args.args[0].data, 0.)
        self.assertAlmostEqual(node.steer_pub.publish.call_args.args[0].data, -.2)
