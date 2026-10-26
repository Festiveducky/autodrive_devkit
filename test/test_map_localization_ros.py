"""Real sensor/TF transport for frozen-map localization, staleness and reset gating."""

import importlib.util
import json
from pathlib import Path
import tempfile
import time
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class MapLocalizationRosTests(unittest.TestCase):
    def test_stationary_map_pose_then_stale_and_reset(self):
        import numpy as np
        from PIL import Image
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_ros import StaticTransformBroadcaster
        import yaml
        from autodrive_roboracer.map_localization_node import MapLocalizationNode
        from autodrive_roboracer.mapping_session_node import MappingSessionNode
        from test_local_odometry import room_scan
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rr, cc = np.indices((280, 360))
            x, y = (cc+.5)*.025-3.5, (rr+.5)*.025-2.5
            free = (x > -3) & (x < 5) & (y > -2) & (y < 4)
            Image.fromarray(np.flipud(np.where(free, 254, 0).astype(np.uint8))).save(root/'map.pgm')
            (root/'map.yaml').write_text(yaml.safe_dump(dict(
                image='map.pgm', resolution=.025, origin=[-3.5, -2.5, 0.],
                negate=0, free_thresh=.25, occupied_thresh=.65)))
            rclpy.init(args=['--ros-args', '-p', f'map_file:={root}/map.yaml',
                            '-p', f'output_dir:={root}/logs', '-p', 'mode:=localization',
                            '-p', 'localization_health_topic:=/map_localization/status'])
            localizer = session = publisher = executor = None
            try:
                localizer = MapLocalizationNode()
                session = MappingSessionNode()
                publisher = rclpy.create_node('map_localization_fixture')
                executor = SingleThreadedExecutor()
                executor.add_node(localizer)
                executor.add_node(session)
                executor.add_node(publisher)
                broadcaster = StaticTransformBroadcaster(publisher)
                transforms = []
                for parent, child, offset in [('odom', 'roboracer_1', 0.),
                                              ('roboracer_1', 'lidar', .2733)]:
                    t = TransformStamped()
                    t.header.frame_id, t.child_frame_id = parent, child
                    t.transform.translation.x, t.transform.rotation.w = offset, 1.
                    transforms.append(t)
                broadcaster.sendTransform(transforms)
                scan_pub = publisher.create_publisher(LaserScan, '/autodrive/roboracer_1/lidar', 1)
                health_pub = publisher.create_publisher(String, '/local_odometry/status', 1)
                raw_pub = publisher.create_publisher(Odometry, '/local_odometry/lidar_odometry', 1)
                received = {}
                subscriptions = [
                    publisher.create_subscription(
                        String, '/map_localization/status',
                        lambda m: received.update(status=json.loads(m.data)), 1),
                    publisher.create_subscription(
                        PoseWithCovarianceStamped, '/pose',
                        lambda m: received.update(pose=m), 1),
                    publisher.create_subscription(
                        String, '/mapping_session/status',
                        lambda m: received.update(session=json.loads(m.data)), 1)]
                ranges, start, increment = room_scan([.2733, 0., 0.])
                last, began = -1., time.monotonic()
                end, revised = began+3., False
                while time.monotonic() < end:
                    if not revised and time.monotonic()-began > 1.5:
                        # Simulate a revised filtered odometry trajectory. The raw
                        # scan motion and physical room have not moved.
                        transforms[0].transform.translation.x = .3
                        transforms[0].transform.rotation.z = float(np.sin(.15/2))
                        transforms[0].transform.rotation.w = float(np.cos(.15/2))
                        broadcaster.sendTransform(transforms)
                        revised = True
                    if time.monotonic()-last > .1:
                        last = time.monotonic()
                        scan = LaserScan()
                        scan.header.frame_id = 'lidar'
                        scan.header.stamp = publisher.get_clock().now().to_msg()
                        scan.angle_min, scan.angle_increment = float(start), float(increment)
                        scan.range_min, scan.range_max, scan.ranges = .06, 10., ranges.tolist()
                        scan_pub.publish(scan)
                        raw = Odometry()
                        raw.header.frame_id, raw.child_frame_id = 'odom', 'roboracer_1'
                        raw.header.stamp = scan.header.stamp
                        raw.pose.pose.orientation.w = 1.
                        raw_pub.publish(raw)
                        health_pub.publish(String(data=json.dumps(dict(
                            epoch=0, tracking_valid=True, reset_pending=False))))
                    executor.spin_once(timeout_sec=.005)
                self.assertTrue(received.get('status', {}).get('tracking_valid'), received)
                self.assertTrue(received.get('session', {}).get('tracking_valid'), received)
                self.assertAlmostEqual(received['pose'].pose.pose.position.x, 0., delta=.02)
                self.assertAlmostEqual(received['pose'].pose.pose.position.y, 0., delta=.02)
                end = time.monotonic()+.6
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=.01)
                self.assertFalse(received['status']['tracking_valid'])
                localizer.initial = np.array([1.2, -.4, .2])
                localizer.on_odometry_health(String(data=json.dumps(dict(
                    epoch=1, tracking_valid=False, reset_pending=True))))
                self.assertIsNone(localizer.correction)
                self.assertIsNone(localizer.localizer)
                self.assertFalse(localizer.odometry_valid)
                np.testing.assert_array_equal(localizer.initial, np.zeros(3))
                self.assertEqual(len(subscriptions), 3)
            finally:
                if executor is not None:
                    executor.shutdown()
                if localizer is not None:
                    localizer.log.close()
                    localizer.destroy_node()
                if session is not None:
                    session.log.close()
                    session.destroy_node()
                if publisher is not None:
                    publisher.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
