"""Validated wheel/LiDAR/gyro measurements for sensor-only planar EKF odometry."""

import json
import math
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_localization.srv import SetPose
from sensor_msgs.msg import Imu, JointState, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from autodrive_roboracer.local_odometry import (
    EncoderScale, PointToLineMatcher, TimedBuffer, WheelTracker,
    body_motion, motion_velocity, scan_points, sensor_motion, twist_covariance, integrate_pose,
)


def stamp_seconds(msg):
    """Read the common ROS timestamp domain without using receipt time as acquisition."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


class LocalOdometryNode(Node):
    """Publish measurements only; robot_localization owns integrated pose and TF."""

    def __init__(self):
        super().__init__('local_odometry_node')
        defaults = {
            'meters_per_encoder_unit': 0.0, 'lidar_x': 0.2733, 'lidar_y': 0.0,
            'lidar_yaw': 0.0, 'max_scan_interval': 0.25, 'max_speed': 8.0,
            'output_dir': str(Path.home() / 'roboracer_odometry'),
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.mount = np.array([float(self.get_parameter(key).value)
                               for key in ('lidar_x', 'lidar_y', 'lidar_yaw')])
        self.max_interval = float(self.get_parameter('max_scan_interval').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        if (not np.isfinite(self.mount).all() or not 0 < self.max_interval <= 1
                or not math.isfinite(self.max_speed) or self.max_speed <= 0):
            raise ValueError('invalid odometry geometry or motion limits')
        self.scale = EncoderScale(float(self.get_parameter('meters_per_encoder_unit').value))
        self.matcher = PointToLineMatcher()
        self.output_dir = Path(str(self.get_parameter('output_dir').value)).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.log = (self.output_dir / f'odometry_{time.time_ns()}.jsonl').open('x')
        self.epoch = 0
        self.last_reset_receipt = -math.inf
        self.reset_pending = False
        self.last_scale = None
        self.counters = {}
        self.clear_baselines()
        self.wheel_pub = self.create_publisher(
            TwistWithCovarianceStamped, '/local_odometry/wheel_twist', 1)
        self.lidar_pub = self.create_publisher(
            TwistWithCovarianceStamped, '/local_odometry/lidar_twist', 1)
        self.pose_pub = self.create_publisher(Odometry, '/local_odometry/lidar_odometry', 1)
        self.imu_pub = self.create_publisher(Imu, '/local_odometry/imu', 1)
        self.status_pub = self.create_publisher(String, '/local_odometry/status', 1)
        self.reset_client = self.create_client(SetPose, '/local_odometry/set_pose')
        self.reset_service = self.create_service(Trigger, '/local_odometry/reset', self.reset)
        prefix = '/autodrive/roboracer_1/'
        self.subscriptions_kept = [
            self.create_subscription(
                LaserScan, prefix + 'lidar', self.scan, qos_profile_sensor_data),
            self.create_subscription(Imu, prefix + 'imu', self.imu, qos_profile_sensor_data),
        ]
        for key in ('left', 'right'):
            self.subscriptions_kept.append(self.create_subscription(
                JointState, prefix + key + '_encoder',
                lambda msg, side=key: self.encoder(side, msg), qos_profile_sensor_data))
        for key in ('lap_count', 'collision_count'):
            self.subscriptions_kept.append(self.create_subscription(
                Int32, prefix + key, lambda msg, key=key: self.counter(key, msg), 1))
        self.status_timer = self.create_timer(0.5, self.report)
        self.get_logger().info('Sensor-only odometry: no IPS/world-pose subscription.')

    def clear_baselines(self):
        """Start a new measurement epoch without carrying derivatives across a reset."""
        self.gyro = TimedBuffer()
        self.wheels = WheelTracker()
        self.previous = None
        self.velocity = np.zeros(3)
        self.lidar_pose = np.zeros(3)
        self.lidar_pose_covariance = np.eye(3) * 1e-6
        self.last_lidar_stamp = None
        self.last_imu_stamp = None
        self.quality = {'reason': 'waiting for scans', 'valid': False}
        self.accepted = self.rejected = 0

    def reset(self, request, response):
        """Reset sensor baselines and the EKF together; a reset defines a new epoch."""
        if self.reset_pending:
            response.success = False
            response.message = 'reset already pending'
            return response
        if not self.reset_client.service_is_ready():
            response.success = False
            response.message = 'EKF set_pose service unavailable; restart odometry after reset'
            return response
        self.reset_pending = True
        self.clear_baselines()
        self.epoch += 1
        self.last_reset_receipt = time.monotonic()
        message = SetPose.Request()
        message.pose = PoseWithCovarianceStamped()
        message.pose.header.frame_id = 'odom'
        message.pose.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.pose.orientation.w = 1.0
        for index in (0, 7, 35):
            message.pose.pose.covariance[index] = 1e-6
        future = self.reset_client.call_async(message)

        def done(result):
            try:
                result.result()
                self.clear_baselines()
                self.reset_pending = False
                self.get_logger().info(f'Odometry reset complete; epoch={self.epoch}')
            except Exception as exc:
                self.get_logger().error(f'EKF reset failed; outputs paused: {exc}')

        future.add_done_callback(done)
        response.success = True
        response.message = (
            f'reset requested; wait for epoch {self.epoch} and reset_pending=false')
        return response

    def counter(self, key, msg):
        """Coalesce counter rollbacks into one requested EKF/sensor reset."""
        old = self.counters.get(key)
        self.counters[key] = msg.data
        if (old is not None and msg.data < old and not self.reset_pending
                and time.monotonic() - self.last_reset_receipt > 1):
            reply = self.reset(Trigger.Request(), Trigger.Response())
            if not reply.success:
                self.clear_baselines()
                self.get_logger().warning(reply.message)

    def imu(self, msg):
        """Use finite yaw rate only; never fuse the simulator's absolute orientation."""
        stamp = stamp_seconds(msg)
        yaw_rate = msg.angular_velocity.z
        if (self.reset_pending or not math.isfinite(yaw_rate)
                or msg.angular_velocity_covariance[0] == -1 or msg.header.frame_id != 'imu'):
            return
        if self.last_imu_stamp is not None and stamp < self.last_imu_stamp:
            self.reset(Trigger.Request(), Trigger.Response())
            return
        if not self.gyro.add(stamp, yaw_rate):
            return
        self.last_imu_stamp = stamp
        validated = Imu()
        validated.header = msg.header
        validated.orientation_covariance[0] = -1.0
        validated.linear_acceleration_covariance[0] = -1.0
        validated.angular_velocity.z = yaw_rate
        # Receipt-stamped simulator rates need independent scan consistency.
        # Keep raw gyro for initialization; fuse only when recently corroborated.
        validated.angular_velocity_covariance[8] = 0.04
        if (self.last_lidar_stamp is not None
                and 0 <= stamp - self.last_lidar_stamp < 0.2
                and abs(yaw_rate - self.velocity[2]) < 0.05):
            self.imu_pub.publish(validated)

    def encoder(self, side, msg):
        """Use calibrated forward wheel speed; leave lateral velocity unconstrained."""
        if self.reset_pending or len(msg.position) != 1 or not math.isfinite(msg.position[0]):
            return
        pair = self.wheels.observe(side, stamp_seconds(msg), msg.position[0])
        if pair is None or self.scale.scale is None:
            return
        stamp, raw_rate = pair
        current, earlier = self.wheels.position(stamp), self.wheels.position(stamp - 0.2)
        if current is None or earlier is None:
            return
        raw_rate = (current - earlier) / 0.2
        speed = raw_rate * self.scale.scale
        if abs(speed) > self.max_speed:
            return
        if self.last_lidar_stamp is not None and abs(stamp - self.last_lidar_stamp) < 0.2:
            if abs(speed - self.velocity[0]) > 0.5 + 0.35 * abs(self.velocity[0]):
                return
        covariance = np.diag([max(0.25, 0.3 * abs(speed)) ** 2, 1e6, 1e6])
        self.publish_twist(self.wheel_pub, msg.header.stamp, [speed, 0, 0], covariance)

    @staticmethod
    def publish_twist(publisher, stamp, velocity, covariance):
        """Express twists at the rear axle, with covariance in x/y/yaw-rate order."""
        message = TwistWithCovarianceStamped()
        message.header.stamp = stamp
        message.header.frame_id = 'roboracer_1'
        message.twist.twist.linear.x = float(velocity[0])
        message.twist.twist.linear.y = float(velocity[1])
        message.twist.twist.angular.z = float(velocity[2])
        full = np.eye(6) * 1e6
        full[np.ix_([0, 1, 5], [0, 1, 5])] = covariance
        message.twist.covariance = full.ravel().tolist()
        publisher.publish(message)

    def scan(self, msg):
        """Match consecutive scans with a gyro/last-velocity initial guess."""
        if self.reset_pending or msg.header.frame_id != 'lidar':
            return
        stamp = stamp_seconds(msg)
        try:
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                 msg.range_min, msg.range_max)
        except ValueError:
            self.quality = {'reason': 'invalid scan geometry', 'valid': False}
            self.previous = None
            return
        previous, self.previous = self.previous, (stamp, points)
        if previous is None:
            return
        dt = stamp - previous[0]
        yaw_delta = self.gyro.integral(previous[0], stamp)
        if not 0.01 < dt <= self.max_interval:
            self.lidar_pose_covariance += np.diag([0.25, 0.25, 0.04])
            self.velocity[:] = 0
            self.rejected += 1
            self.quality = {'reason': 'scan gap or reversed stamp', 'valid': False}
            return
        prior = self.velocity * dt
        # Raw gyro timing/scale is not established. A disagreement invalidates that
        # prior, not an independently observable scan match (especially in turns).
        gyro_prior_available = yaw_delta is not None
        if yaw_delta is not None and abs(float(yaw_delta) / dt - self.velocity[2]) < 0.2:
            prior[2] = float(yaw_delta)
        match = self.matcher.match(previous[1], points, sensor_motion(prior, self.mount))
        self.quality = {
            'valid': match.valid, 'reason': match.reason, 'residual_m': match.residual_m,
            'overlap': match.overlap, 'condition': match.condition,
            'correspondences': match.correspondences,
            'gyro_prior_available': gyro_prior_available,
        }
        if not match.valid:
            self.predict_missing_motion(dt)
            self.rejected += 1
            return
        motion = body_motion(match.motion, self.mount)
        velocity = motion_velocity(motion, dt)
        if np.linalg.norm(velocity[:2]) > self.max_speed or abs(velocity[2]) > 6:
            self.predict_missing_motion(dt)
            self.quality.update(valid=False, reason='implausible scan motion')
            self.rejected += 1
            return
        self.accepted += 1
        self.velocity = velocity
        self.last_lidar_stamp = stamp
        covariance = twist_covariance(match.motion, match.covariance, self.mount, dt)
        self.publish_twist(self.lidar_pub, msg.header.stamp, velocity, covariance)
        derivative = np.empty((3, 3))
        for i in range(3):
            offset = np.zeros(3)
            offset[i] = 1e-5
            derivative[:, i] = (body_motion(match.motion + offset, self.mount)
                                - body_motion(match.motion - offset, self.mount)) / 2e-5
        motion_covariance = (derivative @ match.covariance @ derivative.T
                             + np.diag([2e-6, 2e-6, 1e-7]))
        self.lidar_pose, self.lidar_pose_covariance = integrate_pose(
            self.lidar_pose, self.lidar_pose_covariance, motion, motion_covariance)
        pose = Odometry()
        pose.header.stamp, pose.header.frame_id = msg.header.stamp, 'odom'
        pose.child_frame_id = 'roboracer_1'
        pose.pose.pose.position.x, pose.pose.pose.position.y = self.lidar_pose[:2].tolist()
        pose.pose.pose.orientation.z = math.sin(self.lidar_pose[2] / 2)
        pose.pose.pose.orientation.w = math.cos(self.lidar_pose[2] / 2)
        full = np.eye(6) * 1e6
        full[np.ix_([0, 1, 5], [0, 1, 5])] = self.lidar_pose_covariance
        pose.pose.covariance = full.ravel().tolist()
        self.pose_pub.publish(pose)
        old, new = self.wheels.position(previous[0]), self.wheels.position(stamp)
        if old is not None and new is not None:
            self.scale.observe(dt, new - old, motion)
        if self.scale.scale != self.last_scale and self.scale.scale is not None:
            self.last_scale = self.scale.scale
            calibration = {'meters_per_encoder_unit': self.scale.scale,
                           'relative_median_spread': self.scale.relative_spread,
                           'source': 'configured' if self.scale.configured else 'lidar_only'}
            (self.output_dir / 'encoder_calibration.json').write_text(
                json.dumps(calibration, indent=2) + '\n')

    def predict_missing_motion(self, dt):
        """Carry a missing scan interval as uncertain prediction, never a zero observation."""
        motion = self.velocity * dt
        self.lidar_pose, self.lidar_pose_covariance = integrate_pose(
            self.lidar_pose, self.lidar_pose_covariance, motion,
            np.diag([0.25, 0.25, 0.04]) * dt)

    def report(self):
        """Report rejection reasons and missing/stale sensors without inventing zeros."""
        now = self.get_clock().now().nanoseconds / 1e9
        state = {
            'stamp_s': now, 'epoch': self.epoch, 'reset_pending': self.reset_pending,
            'accepted_scans': self.accepted, 'rejected_scans': self.rejected,
            'last_match': self.quality,
            'lidar_age_s': None if self.last_lidar_stamp is None else now - self.last_lidar_stamp,
            'imu_age_s': None if self.last_imu_stamp is None else now - self.last_imu_stamp,
            'meters_per_encoder_unit': self.scale.scale,
            'encoder_relative_spread': self.scale.relative_spread,
            'encoder_scale_samples': len(self.scale.candidates),
            'tracking_valid': bool(
                not self.reset_pending and self.last_lidar_stamp is not None
                and self.last_imu_stamp is not None
                and 0 <= now - self.last_lidar_stamp <= self.max_interval
                and 0 <= now - self.last_imu_stamp <= self.max_interval),
            'velocity_body_m_s_rad_s': self.velocity.tolist(),
        }
        text = json.dumps(state, allow_nan=False)
        self.status_pub.publish(String(data=text))
        self.log.write(text + '\n')
        self.log.flush()


def main(args=None):
    """Run the measurement adapter; never publish actuator commands."""
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = LocalOdometryNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.report()
            node.log.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
