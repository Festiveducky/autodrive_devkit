"""Exercise measured-speed ROS transport with remapped, non-actuating outputs."""

import importlib.util
import json
import tempfile
import time
import unittest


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
                          '/mapping_controller/status', '/mapping_controller/enable'):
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


if __name__ == '__main__':
    unittest.main()
