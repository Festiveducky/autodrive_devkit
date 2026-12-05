"""Validated wheel/LiDAR/gyro measurements for sensor-only planar EKF odometry."""

import json
import math
from pathlib import Path
import signal
import time
from collections import deque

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
from autodrive_roboracer.ros_timing import wall_timer, sensor_stamp_fresh
from autodrive_roboracer.longitudinal_velocity import LongitudinalVelocity

from autodrive_roboracer.local_odometry import (
    EncoderScale, PointToLineMatcher, TimedBuffer, WheelTracker,
    body_motion, motion_velocity, scan_points, sensor_motion, twist_covariance, integrate_pose,
    aligned_motion_speeds,
    compose, inverse,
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
            'encoder_calibration_file': '',
            'refine_encoder_scale': True,
            'allow_partial_geometry': False, 'use_imu_speed_observer': False,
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
        refine_scale = bool(self.get_parameter('refine_encoder_scale').value)
        self.scale = EncoderScale(float(self.get_parameter('meters_per_encoder_unit').value),
                                  refine_restored=refine_scale)
        calibration_file = str(self.get_parameter('encoder_calibration_file').value)
        if calibration_file:
            self.scale.restore(json.loads(Path(calibration_file).read_text()))
            policy = 'refinement enabled' if refine_scale else 'frozen for racing'
            self.get_logger().info(f'Restored LiDAR encoder calibration from {calibration_file}; '
                                   + policy)
        if not refine_scale and self.scale.scale is None:
            raise ValueError(
                'fixed encoder mode requires a calibration file or explicit conversion')
        self.matcher = PointToLineMatcher()
        self.allow_partial = bool(self.get_parameter('allow_partial_geometry').value)
        self.use_observer = bool(self.get_parameter('use_imu_speed_observer').value)
        self.pending_scans = deque(maxlen=3)
        self.output_dir = Path(str(self.get_parameter('output_dir').value)).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.log = (self.output_dir / f'odometry_{time.time_ns()}.jsonl').open('x')
        self.motion_inputs = ((self.output_dir / f'motion_inputs_{time.time_ns()}.jsonl')
                              .open('x', buffering=65536) if self.use_observer else None)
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
        self.motion_pub = self.create_publisher(
            TwistWithCovarianceStamped, '/local_odometry/longitudinal_twist', 1)
        self.predicted_pose_pub = self.create_publisher(
            Odometry, '/local_odometry/predicted_odometry', 1)
        self.imu_pub = self.create_publisher(Imu, '/local_odometry/imu', 1)
        self.status_pub = self.create_publisher(String, '/local_odometry/status', 1)
        self.reset_client = self.create_client(SetPose, '/local_odometry/set_pose')
        self.reset_service = self.create_service(Trigger, '/local_odometry/reset', self.reset)
        prefix = '/autodrive/roboracer_1/'
        self.subscriptions_kept = [
            self.create_subscription(
                LaserScan, prefix + 'lidar', self.queue_scan, qos_profile_sensor_data),
            self.create_subscription(Imu, prefix + 'imu', self.imu, qos_profile_sensor_data),
        ]
        for key in ('left', 'right'):
            self.subscriptions_kept.append(self.create_subscription(
                JointState, prefix + key + '_encoder',
                lambda msg, side=key: self.encoder(side, msg), qos_profile_sensor_data))
        for key in ('lap_count', 'collision_count'):
            self.subscriptions_kept.append(self.create_subscription(
                Int32, prefix + key, lambda msg, key=key: self.counter(key, msg), 1))
        self.status_timer = wall_timer(self, .5, self.report)
        self.scan_timer = wall_timer(self, .01, self.process_scans)
        self.get_logger().info('Sensor-only odometry: no IPS/world-pose subscription.')

    def clear_baselines(self):
        """Start a new measurement epoch without carrying derivatives across a reset."""
        self.gyro = TimedBuffer()
        self.wheels = WheelTracker()
        self.previous = None
        self.pending_scans.clear()
        self.velocity = np.zeros(3)
        self.longitudinal = LongitudinalVelocity(maximum_speed=self.max_speed,
            trace=self.record_motion_input if self.use_observer else None)
        self.lidar_pose = np.zeros(3)
        self.lidar_pose_covariance = np.eye(3) * 1e-6
        self.scan_poses = TimedBuffer()
        self.wheel_disagreements = 0
        self.aligned_speeds = None
        self.last_rejection = None
        self.last_lidar_stamp = None
        self.last_imu_stamp = None
        self.quality = {'reason': 'waiting for scans', 'valid': False}
        self.accepted = self.rejected = 0

    def queue_scan(self, msg):
        """Allow same-packet encoder/IMU callbacks to arrive before scan processing."""
        self.pending_scans.append((time.monotonic(), msg))

    def process_scans(self):
        if not self.pending_scans:
            return
        receipt, msg = self.pending_scans[0]
        stamp = stamp_seconds(msg)
        ready = (self.gyro.at(stamp, extrapolation=0) is not None
                 and all(b.at(stamp, extrapolation=0) is not None
                         for b in self.wheels.history.values()))
        if ready or time.monotonic()-receipt > .1:
            self.pending_scans.popleft()
            self.scan(msg)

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
        if (getattr(self, 'use_observer', False)
                and msg.linear_acceleration_covariance[0] != -1):
            self.longitudinal.imu(stamp, msg.linear_acceleration.x, yaw_rate)
            self.publish_longitudinal(msg.header.stamp)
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
        current, earlier = self.wheels.position(stamp), self.wheels.position(stamp - 0.1)
        if current is None or earlier is None:
            return
        raw_rate = (current - earlier) / 0.1
        speed = raw_rate * self.scale.scale
        if abs(speed) > self.max_speed:
            return
        if getattr(self, 'use_observer', False):
            self.longitudinal.wheel(stamp, speed)
            self.publish_longitudinal(msg.header.stamp)
        comparison = (None if self.quality.get('partial_geometry', False) else
                      aligned_motion_speeds(self.wheels, self.scan_poses, self.scale.scale, stamp))
        self.aligned_speeds = comparison
        if comparison is not None:
            wheel_average, scan_average = comparison
            if abs(wheel_average-scan_average) > .5+.35*abs(scan_average):
                self.wheel_disagreements += 1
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

    def publish_longitudinal(self, stamp):
        seconds = stamp.sec+stamp.nanosec/1e9
        estimate = self.longitudinal.estimate(seconds)
        if estimate is not None:
            self.publish_twist(self.motion_pub, stamp, [estimate['speed'], 0., self.longitudinal.yaw],
                               np.diag([estimate['variance'], 1e6, .1]))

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
            self.scan_poses.add(stamp, self.lidar_pose)
            return
        dt = stamp - previous[0]
        yaw_delta = self.gyro.integral(previous[0], stamp)
        if not 0.001 < dt <= self.max_interval:
            self.lidar_pose_covariance += np.diag([0.25, 0.25, 0.04])
            self.velocity[:] = 0
            self.rejected += 1
            self.quality = {'reason': 'scan gap or reversed stamp', 'valid': False}
            return
        prior = self.motion_prior(previous[0], stamp, prefer_wheels=self.allow_partial)
        # Raw gyro timing/scale is not established. A disagreement invalidates that
        # prior, not an independently observable scan match (especially in turns).
        gyro_prior_available = yaw_delta is not None
        if yaw_delta is not None and abs(float(yaw_delta) / dt - self.velocity[2]) < 0.2:
            prior[2] = float(yaw_delta)
        wheel_ready = all(b.at(previous[0], extrapolation=0) is not None
                          and b.at(stamp, extrapolation=0) is not None
                          for b in self.wheels.history.values())
        partial = (self.allow_partial and self.scale.scale is not None
                   and wheel_ready and gyro_prior_available)
        match = self.matcher.match(previous[1], points, sensor_motion(prior, self.mount),
                                   allow_partial=partial)
        retried = False
        if not match.valid:
            # A poor wheel/last-frame initial guess is not a failed sensor scan.
            # Retry the same bounded local fit from translation zero with the
            # independent gyro rotation; all overlap/residual/observability gates stay.
            alternative = np.array([0., 0., float(yaw_delta) if yaw_delta is not None else 0.])
            if abs(alternative[2]) <= 6*dt:
                retry = self.matcher.match(previous[1], points,
                                           sensor_motion(alternative, self.mount))
                if retry.valid:
                    match, retried = retry, True
        self.quality = {
            'valid': match.valid, 'reason': match.reason, 'residual_m': match.residual_m,
            'overlap': match.overlap, 'condition': match.condition,
            'correspondences': match.correspondences,
            'partial_geometry': match.partial_geometry,
            'gyro_prior_available': gyro_prior_available,
            'prior_motion': prior.tolist(), 'retried_from_independent_seed': retried,
        }
        if not match.valid:
            self.last_rejection = dict(self.quality, stamp_s=stamp, dt_s=dt)
            self.predict_missing_motion(dt, prior)
            if (getattr(self, 'use_observer', False)
                    and self.longitudinal.estimate(stamp) is not None):
                # Prediction is separate from measured LiDAR odometry. It seeds
                # map ICP only, whose independent validation remains mandatory.
                predicted = Odometry()
                predicted.header.stamp, predicted.header.frame_id = msg.header.stamp, 'odom'
                predicted.child_frame_id = 'roboracer_1'
                predicted.pose.pose.position.x, predicted.pose.pose.position.y = self.lidar_pose[:2].tolist()
                predicted.pose.pose.orientation.z = math.sin(self.lidar_pose[2]/2)
                predicted.pose.pose.orientation.w = math.cos(self.lidar_pose[2]/2)
                full = np.eye(6)*1e6
                full[np.ix_([0, 1, 5], [0, 1, 5])] = self.lidar_pose_covariance
                predicted.pose.covariance = full.ravel().tolist()
                self.predicted_pose_pub.publish(predicted)
            self.rejected += 1
            return
        motion = body_motion(match.motion, self.mount)
        velocity = motion_velocity(motion, dt)
        if np.linalg.norm(velocity[:2]) > self.max_speed or abs(velocity[2]) > 6:
            self.predict_missing_motion(dt, prior)
            self.quality.update(valid=False, reason='implausible scan motion')
            self.last_rejection = dict(self.quality, stamp_s=stamp, dt_s=dt)
            self.rejected += 1
            return
        self.accepted += 1
        self.velocity = velocity
        self.last_lidar_stamp = stamp
        covariance = twist_covariance(match.motion, match.covariance, self.mount, dt)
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
        self.scan_poses.add(stamp, self.lidar_pose)
        # Report ground motion over a physical window, not a possibly repeated
        # single packet increment. Timestamp its midpoint so EKF history handles
        # the averaging delay instead of treating it as current velocity.
        averaged = self.scan_poses.at(stamp-.1, extrapolation=0)
        velocity_stamp = msg.header.stamp
        measured_velocity = velocity
        if averaged is not None:
            measured_velocity = motion_velocity(compose(inverse(averaged), self.lidar_pose), .1)
            velocity_stamp = rclpy.time.Time(nanoseconds=round((stamp-.05)*1e9)).to_msg()
        self.publish_twist(self.lidar_pub, velocity_stamp, measured_velocity,
                           covariance+np.diag([.15**2, .15**2, .1**2]))
        if getattr(self, 'use_observer', False) and not match.partial_geometry:
            # Compare both sensors over the identical physical 100 ms window.
            # A poorly conditioned scan alone cannot anchor speed, but agreement
            # with positive calibrated wheel motion can recover a stale filter.
            comparison = (aligned_motion_speeds(self.wheels, self.scan_poses,
                                               self.scale.scale, stamp)
                          if averaged is not None else None)
            self.longitudinal.scan(velocity_stamp.sec+velocity_stamp.nanosec/1e9,
                                   measured_velocity[0], condition=match.condition,
                                   wheel_speed=None if comparison is None else comparison[0])
            self.publish_longitudinal(msg.header.stamp)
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
        if old is not None and new is not None and not match.partial_geometry:
            self.scale.observe(dt, new - old, motion)
        if self.scale.scale != self.last_scale and self.scale.scale is not None:
            self.last_scale = self.scale.scale
            calibration = {'meters_per_encoder_unit': self.scale.scale,
                           'relative_median_spread': self.scale.relative_spread,
                           'source': 'configured' if self.scale.configured else 'lidar_only'}
            (self.output_dir / 'encoder_calibration.json').write_text(
                json.dumps(calibration, indent=2) + '\n')

    def motion_prior(self, start, end, prefer_wheels=False):
        """Use calibrated wheel displacement even after a repeated scan reports zero.

        This seeds ICP only; it does not certify a LiDAR measurement. Encoder
        interpolation must bracket both acquisition times and obey the speed limit.
        """
        velocity = self.velocity.copy()
        poses = getattr(self, 'scan_poses', None)
        averaged = False
        if poses is not None:
            a, b = poses.at(start-.15, extrapolation=0), poses.at(start, extrapolation=0)
            if a is not None and b is not None:
                candidate = motion_velocity(compose(inverse(a), b), .15)
                if np.linalg.norm(candidate[:2]) <= self.max_speed and abs(candidate[2]) <= 6:
                    velocity, averaged = candidate, True
        motion = velocity * (end-start)
        if self.scale.scale is not None:
            pairs = [(buffer.at(start, extrapolation=0), buffer.at(end, extrapolation=0))
                     for buffer in self.wheels.history.values()]
            if all(a is not None and b is not None for a, b in pairs):
                distance = float(sum(b-a for a, b in pairs)/len(pairs))*self.scale.scale
                rate = distance/(end-start)
                consistent = (prefer_wheels or not averaged or abs(velocity[0]) < .3
                              or abs(rate-velocity[0]) <= .5+.35*abs(velocity[0]))
                if (math.isfinite(distance) and abs(rate) <= self.max_speed and consistent):
                    motion[0] = distance
        if getattr(self, 'use_observer', False):
            inertial_distance = self.longitudinal.displacement(start, end)
            if inertial_distance is not None:
                motion[0] = inertial_distance
        return motion

    def predict_missing_motion(self, dt, motion=None):
        """Carry a missing scan interval as uncertain prediction, never a zero observation."""
        motion = self.velocity * dt if motion is None else motion
        self.lidar_pose, self.lidar_pose_covariance = integrate_pose(
            self.lidar_pose, self.lidar_pose_covariance, motion,
            np.diag([0.25, 0.25, 0.04]) * dt)

    def record_motion_input(self, row):
        # Buffered causal inputs allow replay of a failed high-speed observer,
        # without logging truth or flushing disk on every sensor callback.
        self.motion_inputs.write(json.dumps(dict(row, epoch=self.epoch))+'\n')

    def report(self):
        """Report rejection reasons and missing/stale sensors without inventing zeros."""
        now = self.get_clock().now().nanoseconds / 1e9
        inertial = (self.longitudinal.estimate(now) if getattr(self, 'use_observer', False) else None)
        state = {
            'stamp_s': now, 'epoch': self.epoch, 'reset_pending': self.reset_pending,
            'accepted_scans': self.accepted, 'rejected_scans': self.rejected,
            'last_match': self.quality,
            'last_rejection': self.last_rejection,
            'lidar_age_s': None if self.last_lidar_stamp is None else now - self.last_lidar_stamp,
            'imu_age_s': None if self.last_imu_stamp is None else now - self.last_imu_stamp,
            'meters_per_encoder_unit': self.scale.scale,
            'encoder_relative_spread': self.scale.relative_spread,
            'encoder_scale_samples': len(self.scale.candidates),
            'encoder_restored_scale': self.scale.restored_scale,
            'encoder_candidate_accepted': self.scale.candidate_accepted,
            'encoder_refinement_enabled': bool(
                not self.scale.configured and self.scale.refine_restored),
            'wheel_scan_aligned_speeds_m_s': self.aligned_speeds,
            'wheel_disagreement_rejections': self.wheel_disagreements,
            'tracking_valid': bool(
                not self.reset_pending and self.last_lidar_stamp is not None
                and self.last_imu_stamp is not None
                and sensor_stamp_fresh(now, self.last_lidar_stamp, self.max_interval)
                and sensor_stamp_fresh(now, self.last_imu_stamp, self.max_interval)),
            'velocity_body_m_s_rad_s': self.velocity.tolist(),
            'motion_prediction_valid': bool(inertial is not None and not self.reset_pending),
            'longitudinal_observer': inertial,
            'longitudinal_wheel_rejections': self.longitudinal.rejected_wheels,
            'longitudinal_wheel_reanchors': self.longitudinal.wheel_reanchors,
            'longitudinal_reason': self.longitudinal.reason,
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
            if node.motion_inputs is not None:
                node.motion_inputs.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
