"""Exercise measured-speed ROS transport with remapped, non-actuating outputs."""

import importlib.util
import json
import tempfile
import time
import unittest

import numpy as np


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class MappingRosTests(unittest.TestCase):
    def test_disable_staleness_and_epoch_reset(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Float32, String
        from autodrive_roboracer.mapping_controller_node import MappingControllerNode

        with tempfile.TemporaryDirectory() as directory:
            args = ['--ros-args', '-p', f'output_dir:={directory}', '-p', 'require_slam:=false']
            for topic in ('/autodrive/roboracer_1/lidar', '/local_odometry/filtered',
                          '/local_odometry/status', '/mapping_session/status',
                          '/autodrive/roboracer_1/throttle_command',
                          '/autodrive/roboracer_1/steering_command',
                          '/mapping_controller/status', '/mapping_controller/enable',
                          '/mapping_controller/finish', '/mapping_controller/prepare_handoff',
                          '/mapping_controller/handoff_steering'):
                args += ['-r', topic + ':=/feature4_test' + topic]
            rclpy.init(args=args)
            node = MappingControllerNode()
            driver = rclpy.create_node('feature4_test_inputs')
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            executor.add_node(driver)
            received = []
            sub = driver.create_subscription(
                Float32, '/feature4_test/autodrive/roboracer_1/throttle_command',
                lambda msg: received.append(msg.data), 1)
            scan_pub = driver.create_publisher(
                LaserScan, '/feature4_test/autodrive/roboracer_1/lidar', 1)
            odom_pub = driver.create_publisher(
                Odometry, '/feature4_test/local_odometry/filtered', 1)
            health_pub = driver.create_publisher(
                String, '/feature4_test/local_odometry/status', 1)

            def spin(seconds):
                until = time.monotonic() + seconds
                while time.monotonic() < until:
                    executor.spin_once(timeout_sec=.01)

            def inputs(epoch=0):
                scan = LaserScan()
                scan.angle_min, scan.angle_increment = -2.3561945, .004363323
                scan.range_min, scan.range_max = .06, 10.
                scan.ranges = [5.] * 1081
                scan_pub.publish(scan)
                odom_pub.publish(Odometry())
                health_pub.publish(String(data=json.dumps(
                    {'tracking_valid': True, 'epoch': epoch})))

            try:
                spin(.4)
                self.assertFalse(node.enabled)
                from std_srvs.srv import SetBool
                node.history = [np.array([1., 0.])]
                node.previous_angle = 1.
                node.enable(SetBool.Request(data=False), SetBool.Response())
                self.assertFalse(node.history)
                self.assertEqual(node.previous_angle, 0.)
                reply = node.require_map(SetBool.Request(data=True), SetBool.Response())
                self.assertTrue(reply.success)
                node.require_map(SetBool.Request(data=False), SetBool.Response())
                node.enabled = True
                reply = node.require_map(SetBool.Request(data=False), SetBool.Response())
                self.assertFalse(reply.success)
                for _ in range(20):
                    inputs()
                    spin(.05)
                self.assertTrue(any(value > 0 for value in received))
                from std_srvs.srv import Trigger
                from types import SimpleNamespace
                from unittest.mock import patch
                node.finish(Trigger.Request(), Trigger.Response())
                spin(.1)
                received.clear()
                for angle in (.3, -.2):
                    command = SimpleNamespace(steering=angle, target_angle=angle,
                                              path_clearance=2., reason='driving')
                    with patch('autodrive_roboracer.mapping_controller_node.compute_mapping_command',
                               return_value=command):
                        for _ in range(4):
                            inputs()
                            spin(.05)
                        self.assertAlmostEqual(node.last_steering, angle)
                self.assertTrue(received and all(value == 0 for value in received))
                self.assertTrue(node.finishing and node.enabled)
                node.prepare_handoff(Trigger.Request(), Trigger.Response())
                self.assertEqual(node.speed_loop.config.target_speed, .35)
                self.assertTrue(node.handoff_preparing and not node.finishing)
                with patch('autodrive_roboracer.mapping_controller_node.arc_clearance', return_value=1.2):
                    for _ in range(8):
                        node.on_handoff_steering(Float32(data=.4))
                        inputs()
                        spin(.05)
                    self.assertAlmostEqual(node.last_steering, .4)
                    self.assertLessEqual(node.speed_loop.reference, .35)
                    with patch('autodrive_roboracer.mapping_controller_node.arc_clearance', return_value=0.):
                        node.on_handoff_steering(Float32(data=.4))
                        inputs()
                        spin(.1)
                        self.assertEqual(received[-1], 0.)
                    node.on_handoff_steering(Float32(data=1.5))
                    inputs()
                    spin(.1)
                    self.assertEqual(received[-1], 0.)
                    node.on_handoff_steering(Float32(data=.4))
                    inputs()
                    spin(.05)
                    node.finish(Trigger.Request(), Trigger.Response())
                    held = node.last_steering
                    node.on_handoff_steering(Float32(data=-.4))
                    for _ in range(4):
                        inputs()
                        spin(.05)
                    self.assertAlmostEqual(node.last_steering, held)
                    self.assertEqual(received[-1], 0.)
                spin(.6)
                self.assertEqual(received[-1], 0)
                inputs(epoch=1)
                spin(.1)
                self.assertFalse(node.enabled)
                self.assertEqual(received[-1], 0)
                self.assertIsNotNone(sub)
            finally:
                executor.shutdown()
                node.log.close()
                node.destroy_node()
                driver.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()

    def test_slam_route_uses_map_transform_and_stops_for_stale_grid(self):
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import Odometry, OccupancyGrid
        from autodrive_roboracer.mapping_controller_node import MappingControllerNode
        from test_mapping_exploration import hairpin_grid, scan_at

        with tempfile.TemporaryDirectory() as directory:
            # This test never spins or enables the driver; all actuators and TF
            # are nevertheless isolated from the simulator and any running race.
            args = ['--ros-args', '-p', f'output_dir:={directory}']
            for topic in ('/autodrive/roboracer_1/throttle_command',
                          '/autodrive/roboracer_1/steering_command', '/tf', '/tf_static'):
                args += ['-r', topic+':=/exploration_test'+topic]
            rclpy.init(args=args)
            node = MappingControllerNode()
            try:
                node.odom = Odometry()
                node.odom.pose.pose.position.x = 5.
                node.odom.pose.pose.position.y = 6.
                node.odom.pose.pose.orientation.w = 1.
                grid = hairpin_grid()
                node.on_scan(scan_at(grid, [5., 6., 0.]))
                self.assertIn('fresh SLAM', node.exploration_command(time.monotonic()).reason)
                msg = OccupancyGrid()
                msg.header.frame_id = 'map'
                msg.info.width, msg.info.height = grid.shape[1], grid.shape[0]
                msg.info.resolution = .1
                msg.info.origin.orientation.w = 1.
                msg.data = grid.ravel().tolist()
                node.on_grid(msg)
                self.assertIn('transform', node.exploration_command(time.monotonic()).reason)
                transform = TransformStamped()
                transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
                transform.header.stamp = node.get_clock().now().to_msg()
                transform.transform.rotation.w = 1.
                node.buffer.set_transform(transform, 'exploration_test')
                node.history = [np.array([x, 6.]) for x in np.arange(1.5, 5., .15)]
                command = node.exploration_command(time.monotonic())
                self.assertEqual(command.reason, 'driving')
                self.assertLess(node.explorer.goal[1], 3.)
                self.assertTrue(node.navigation_file.exists())
                node.grid_time = time.monotonic()-3.1
                self.assertIn('fresh SLAM', node.exploration_command(time.monotonic()).reason)
                self.assertFalse(node.enabled)
            finally:
                node.log.close()
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
