"""Delayed sensor packets still produce fresh, coherent current-time EKF output."""

import importlib.util
import math
from pathlib import Path
import subprocess
import tempfile
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class EkfLatencyTests(unittest.TestCase):
    def test_delayed_absolute_pose_and_velocity_are_predicted_to_now(self):
        self.check_trajectory(turning=False)

    def test_turn_reversals_do_not_keep_old_heading(self):
        self.check_trajectory(turning=True)

    def check_trajectory(self, turning):
        from ament_index_python.packages import get_package_prefix
        from geometry_msgs.msg import TwistWithCovarianceStamped
        from nav_msgs.msg import Odometry
        import numpy as np
        import rclpy
        import yaml
        executable = Path(get_package_prefix('robot_localization')) / \
            'lib/robot_localization/ekf_node'
        source = Path(__file__).resolve().parents[1]/'config/local_odometry_ekf.yaml'
        config = yaml.safe_load(source.read_text())
        params = config['local_odometry_ekf']['ros__parameters']
        self.assertEqual(len(params['process_noise_covariance']), 225)
        params.update(world_frame='latency_odom', odom_frame='latency_odom',
                      map_frame='latency_map', base_link_frame='latency_base',
                      odom0='/latency_test/pose', twist0='/latency_test/velocity')
        for name in list(params):
            if name.startswith('imu0'):
                del params[name]
        rclpy.init()
        node = rclpy.create_node('ekf_latency_probe')
        pose_pub = node.create_publisher(Odometry, '/latency_test/pose', 10)
        velocity_pub = node.create_publisher(
            TwistWithCovarianceStamped, '/latency_test/velocity', 10)
        received = []

        def capture_output(message):
            received.append((node.get_clock().now().nanoseconds/1e9, message))

        sub = node.create_subscription(Odometry, '/latency_test/output', capture_output, 100)
        with tempfile.TemporaryDirectory() as directory:
            cfg = Path(directory)/'ekf.yaml'
            cfg.write_text(yaml.safe_dump(config))
            with (Path(directory)/'ekf.log').open('w+') as log:
                command = [str(executable), '--ros-args', '--params-file', str(cfg),
                           '-r', '__node:=local_odometry_ekf', '-r',
                           'odometry/filtered:=/latency_test/output']
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
                try:
                    start = node.get_clock().now().nanoseconds/1e9
                    last_sent = -1.
                    while node.get_clock().now().nanoseconds/1e9-start < 3.:
                        now = node.get_clock().now().nanoseconds/1e9
                        if now-last_sent >= .1:
                            last_sent = now
                            capture = now-.08
                            stamp = rclpy.time.Time(seconds=capture).to_msg()
                            pose = Odometry()
                            pose.header.frame_id = 'latency_odom'
                            pose.child_frame_id = 'latency_base'
                            pose.header.stamp = stamp
                            pose.pose.pose.position.x = 0. if turning else capture-start
                            angle = .25*math.sin(4*(capture-start)) if turning else 0.
                            pose.pose.pose.orientation.z = math.sin(angle/2)
                            pose.pose.pose.orientation.w = math.cos(angle/2)
                            pose.pose.covariance = (np.eye(6)*1e-4).ravel().tolist()
                            velocity = TwistWithCovarianceStamped()
                            velocity.header.frame_id = 'latency_base'
                            velocity.header.stamp = stamp
                            velocity.twist.twist.linear.x = 0. if turning else 1.
                            velocity.twist.covariance = (np.eye(6)*1e-3).ravel().tolist()
                            pose_pub.publish(pose)
                            velocity_pub.publish(velocity)
                        rclpy.spin_once(node, timeout_sec=.005)
                    recent = [(t, m) for t, m in received if t-start > 1.]
                    log.flush()
                    log.seek(0)
                    evidence = log.read()[-2000:]
                    self.assertGreater(len(recent), 20, evidence)
                    age = [t-m.header.stamp.sec-m.header.stamp.nanosec/1e9 for t, m in recent]
                    error = [abs(m.pose.pose.position.x-(0. if turning else t-start))
                             for t, m in recent]
                    self.assertLess(np.percentile(age, 90), .06, evidence)
                    self.assertLess(np.percentile(error, 95), .06, evidence)
                    if turning:
                        yaw_error = [abs(2*math.atan2(m.pose.pose.orientation.z,
                                                    m.pose.pose.orientation.w)
                                         - .25*math.sin(4*(t-start))) for t, m in recent]
                        self.assertLess(np.sqrt(np.mean(np.square(yaw_error))), .06, evidence)
                finally:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
                    node.destroy_node()
                    rclpy.shutdown()
        assert sub is not None
