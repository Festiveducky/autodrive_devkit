"""Regress stationary SLAM correction timestamps without removing freshness gates."""

import importlib.util
import tempfile
import time
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class MappingSessionRosTests(unittest.TestCase):
    def test_held_map_correction_and_lost_publisher(self):
        import math
        import numpy as np
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import OccupancyGrid
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from autodrive_roboracer.mapping_session_node import MappingSessionNode

        with tempfile.TemporaryDirectory() as directory:
            args = ['--ros-args', '-p', f'output_dir:={directory}']
            for topic in ('/map', '/tf', '/tf_static', '/autodrive/roboracer_1/lidar',
                          '/mapping_session/status', '/mapping_session/save'):
                args += ['-r', topic + ':=/feature5_test' + topic]
            rclpy.init(args=args)
            node = MappingSessionNode()
            source = rclpy.create_node('feature5_test_inputs')
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            executor.add_node(source)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            map_pub = source.create_publisher(OccupancyGrid, '/feature5_test/map', latched)
            static_pub = source.create_publisher(TFMessage, '/feature5_test/tf_static', latched)
            tf_pub = source.create_publisher(TFMessage, '/feature5_test/tf', 10)
            scan_pub = source.create_publisher(
                LaserScan, '/feature5_test/autodrive/roboracer_1/lidar', 1)
            grid = OccupancyGrid()
            grid.header.frame_id = 'map'
            grid.info.resolution = .05
            grid.info.width = grid.info.height = 160
            grid.info.origin.position.x = grid.info.origin.position.y = -4.
            grid.info.origin.orientation.w = 1.
            data = np.zeros((160, 160), dtype=np.int8)
            angles = np.linspace(-3 * math.pi / 4, 3 * math.pi / 4, 1081)
            cells = np.floor((2 * np.column_stack((np.cos(angles), np.sin(angles))) + 4) / .05)
            cells = cells.astype(int)
            data[cells[:, 1], cells[:, 0]] = 100
            grid.data = data.ravel().tolist()
            correction = TransformStamped()
            correction.header.frame_id, correction.child_frame_id = 'map', 'odom'
            correction.header.stamp = rclpy.time.Time(
                nanoseconds=source.get_clock().now().nanoseconds - 5000000000).to_msg()
            correction.transform.rotation.w = 1.
            mount = TransformStamped()
            mount.header.frame_id, mount.child_frame_id = 'odom', 'lidar'
            mount.transform.rotation.w = 1.

            def run(seconds, heartbeat):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    scan = LaserScan()
                    scan.header.frame_id = 'lidar'
                    scan.header.stamp = source.get_clock().now().to_msg()
                    scan.angle_min = float(angles[0])
                    scan.angle_increment = float(angles[1] - angles[0])
                    scan.range_min, scan.range_max = .06, 10.
                    scan.ranges = [2.] * 1081
                    scan_pub.publish(scan)
                    if heartbeat:
                        tf_pub.publish(TFMessage(transforms=[correction]))
                    until = time.monotonic() + .05
                    while time.monotonic() < until:
                        executor.spin_once(timeout_sec=.005)

            try:
                # Distance queries outside a tightly cropped raster remain finite
                # only near a real occupied edge; padding itself is not a wall.
                tiny = OccupancyGrid()
                tiny.info.resolution = .05
                tiny.info.width = tiny.info.height = 3
                tiny.data = [0, 0, 0, 0, 0, 100, 0, 0, 0]
                node.on_map(tiny)
                pad = node.field_padding
                self.assertAlmostEqual(node.field[pad+1, pad+3], .05)
                self.assertGreater(node.field[pad+1, pad+6], .15)
                map_pub.publish(grid)
                static_pub.publish(TFMessage(transforms=[mount]))
                run(1.5, True)
                self.assertTrue(node.status['tracking_valid'], node.status)
                self.assertGreater(node.status['scan_map_agreement'], .95)
                run(1.0, False)
                self.assertFalse(node.status['tracking_valid'], node.status)
            finally:
                executor.shutdown()
                node.log.close()
                source.destroy_node()
                node.destroy_node()
                rclpy.shutdown()
                node.listener.dedicated_listener_thread.join(timeout=3)


if __name__ == '__main__':
    unittest.main()
