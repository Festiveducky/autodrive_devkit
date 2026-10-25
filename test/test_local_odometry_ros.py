"""Exercise actual sensor subscriptions on isolated non-actuating ROS topics."""

import importlib.util
import tempfile
import time
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2 rclpy')
class LocalOdometryRosTests(unittest.TestCase):
    """Synthetic physical motion becomes body-frame measurements, not world-pose input."""

    def test_sensor_motion_and_no_ground_truth_subscription(self):
        import numpy as np
        import rclpy
        from geometry_msgs.msg import TwistWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from builtin_interfaces.msg import Time
        from autodrive_roboracer.local_odometry import compose
        from autodrive_roboracer.local_odometry_node import LocalOdometryNode
        from test_local_odometry import room_scan

        with tempfile.TemporaryDirectory() as directory:
            args = ['--ros-args', '-p', f'output_dir:={directory}',
                    '-p', 'meters_per_encoder_unit:=0.004', '--log-level', 'error']
            for key in ('lidar', 'imu', 'left_encoder', 'right_encoder',
                        'lap_count', 'collision_count'):
                args += ['-r', f'/autodrive/roboracer_1/{key}:=/feature3_test/{key}']
            for key in ('wheel_twist', 'lidar_twist', 'lidar_odometry',
                        'imu', 'status', 'set_pose', 'reset'):
                args += ['-r', f'/local_odometry/{key}:=/feature3_test/local/{key}']
            rclpy.init(args=args)
            node = publisher = executor = None
            try:
                node = LocalOdometryNode()
                publisher = rclpy.create_node('feature3_test_sensor_publisher')
                executor = SingleThreadedExecutor()
                executor.add_node(node)
                executor.add_node(publisher)
                received = {}
                kept = [publisher.create_subscription(
                    TwistWithCovarianceStamped, f'/feature3_test/local/{key}',
                    lambda msg, key=key: received.update({key: msg}), 1)
                    for key in ('wheel_twist', 'lidar_twist')]
                kept.append(publisher.create_subscription(
                    Odometry, '/feature3_test/local/lidar_odometry',
                    lambda msg: received.update(lidar_odometry=msg), 1))
                types = {'lidar': LaserScan, 'imu': Imu,
                         'left_encoder': JointState, 'right_encoder': JointState}
                pubs = {key: publisher.create_publisher(typ, '/feature3_test/' + key, 1)
                        for key, typ in types.items()}

                def spin(seconds):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        executor.spin_once(timeout_sec=0.01)

                spin(.3)
                start = publisher.get_clock().now().nanoseconds
                mount = np.array([.2733, 0, 0])
                for i in range(3):
                    stamp = Time(sec=(start + i * 100000000) // 1000000000,
                                 nanosec=(start + i * 100000000) % 1000000000)
                    imu = Imu()
                    imu.header.stamp, imu.header.frame_id = stamp, 'imu'
                    imu.angular_velocity.z = 0.0  # Deliberately inconsistent raw gyro.
                    pubs['imu'].publish(imu)
                    for key in ('left_encoder', 'right_encoder'):
                        msg = JointState()
                        msg.header.stamp = stamp
                        msg.position = [float(i * 10)]
                        pubs[key].publish(msg)
                    spin(.04)
                    body = np.zeros(3)
                    for _ in range(i):
                        body = compose(body, np.array([.04, .01, .12]))
                    pose = compose(body, mount)
                    distances, minimum, increment = room_scan(pose)
                    scan = LaserScan()
                    scan.header.stamp, scan.header.frame_id = stamp, 'lidar'
                    scan.angle_min = float(minimum)
                    scan.angle_increment = float(increment)
                    scan.range_min, scan.range_max = .06, 10.
                    scan.ranges = distances.tolist()
                    pubs['lidar'].publish(scan)
                    spin(.1)
                self.assertIn('lidar_twist', received, node.quality)
                self.assertIn('wheel_twist', received)
                twist = received['lidar_twist']
                self.assertEqual(twist.header.frame_id, 'roboracer_1')
                self.assertAlmostEqual(twist.twist.twist.linear.x, .4, delta=.03)
                self.assertAlmostEqual(twist.twist.twist.linear.y, .1, delta=.04)
                self.assertAlmostEqual(twist.twist.twist.angular.z, 1.2, delta=.05)
                self.assertTrue(np.isfinite(twist.twist.covariance).all())
                pose = received['lidar_odometry']
                self.assertEqual(pose.header.frame_id, 'odom')
                self.assertEqual(pose.child_frame_id, 'roboracer_1')
                self.assertAlmostEqual(pose.pose.pose.position.x, body[0], delta=.01)
                self.assertAlmostEqual(pose.pose.pose.orientation.z, np.sin(.12), delta=.01)
                self.assertTrue(np.isfinite(pose.pose.covariance).all())
                subscribed = [name for name, _ in node.get_subscriber_names_and_types_by_node(
                    node.get_name(), node.get_namespace())]
                self.assertFalse(any(name.endswith('/ips') or name.endswith('/odom')
                                     for name in subscribed), subscribed)
                self.assertEqual(len(kept), 3)
            finally:
                if executor is not None:
                    executor.shutdown()
                if node is not None:
                    node.log.close()
                    node.destroy_node()
                if publisher is not None:
                    publisher.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
