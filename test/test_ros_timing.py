"""Real ROS clock subscription separates physics timers from wall-time supervision."""

import importlib.util
import time
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS runtime')
class RosTimingTests(unittest.TestCase):
    def test_slow_physics_does_not_slow_transport_supervision(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rosgraph_msgs.msg import Clock
        from builtin_interfaces.msg import Time
        from autodrive_roboracer.ros_timing import wall_timer
        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
        node = rclpy.create_node('isolated_clock_probe')
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        counts = {'physics': 0, 'transport': 0}

        def count(key):
            counts[key] += 1

        publisher = node.create_publisher(Clock, '/clock', 1)
        timers = [node.create_timer(.05, lambda: count('physics')),
                  wall_timer(node, .05, lambda: count('transport'))]

        def spin(duration):
            until = time.monotonic()+duration
            while time.monotonic() < until:
                executor.spin_once(timeout_sec=.005)

        try:
            spin(.15)
            publisher.publish(Clock(clock=Time(sec=100)))
            spin(.1)
            baseline = dict(counts)
            for frame in range(1, 31):
                publisher.publish(Clock(clock=Time(sec=100, nanosec=frame*10000000)))
                spin(.04)
            self.assertAlmostEqual(node.get_clock().now().nanoseconds/1e9, 100.3, places=5)
            physical = counts['physics']-baseline['physics']
            transport = counts['transport']-baseline['transport']
            self.assertGreaterEqual(physical, 4)
            self.assertLessEqual(physical, 8)
            self.assertGreater(transport, physical*2)
            self.assertEqual(len(timers), 2)
        finally:
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown()
