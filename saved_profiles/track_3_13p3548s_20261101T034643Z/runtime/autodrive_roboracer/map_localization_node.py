"""Localize LiDAR against a frozen map; publish one map->odom owner, no drive commands."""

from collections import deque
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException

from autodrive_roboracer.local_odometry import compose, inverse, scan_points
from autodrive_roboracer.map_matching import StaticMapMatcher, MapLocalizer
from autodrive_roboracer.track_geometry import TrackMap
from autodrive_roboracer.ros_timing import wall_timer
from autodrive_roboracer.localization_motion import EKFMotionPrior


class MapLocalizationNode(Node):
    def __init__(self):
        super().__init__('map_localization')
        self.declare_parameter('map_file', '')
        self.declare_parameter('initial_pose', [0., 0., 0.])
        self.declare_parameter('reset_pose', [0., 0., 0.])
        self.declare_parameter('output_dir', '/tmp/map_localization')
        self.declare_parameter('use_ekf_motion_prior', False)
        self.declare_parameter('race_completion_mode', False)
        self.race_completion_mode = bool(self.get_parameter('race_completion_mode').value)
        self.use_ekf_motion_prior = bool(self.get_parameter('use_ekf_motion_prior').value)
        self.fused_motion = EKFMotionPrior()
        self.grid = TrackMap.load(str(self.get_parameter('map_file').value))
        self.initial = np.array(self.get_parameter('initial_pose').value, dtype=float)
        self.reset_pose = np.array(self.get_parameter('reset_pose').value, dtype=float)
        if self.initial.shape != (3,) or not np.isfinite(self.initial).all():
            raise ValueError('initial_pose must be finite [x,y,yaw]')
        if self.reset_pose.shape != (3,) or not np.isfinite(self.reset_pose).all():
            raise ValueError('reset_pose must be finite [x,y,yaw]')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, None, spin_thread=True)
        self.broadcaster = TransformBroadcaster(self)
        self.localizer = None
        self.matcher = StaticMapMatcher(self.grid)
        self.scans = deque(maxlen=3)
        self.raw_poses = deque(maxlen=10)
        self.pending_corrections = deque(maxlen=50)
        self.last_tf_stamp = None
        self.last_processed = None
        self.last_good = -math.inf
        self.correction = None
        self.quality = {'reason': 'waiting for timestamped scan', 'valid': False}
        self.epoch, self.odometry_valid = None, False
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/pose', 1)
        self.status_pub = self.create_publisher(String, '/map_localization/status', 1)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                 lambda m: self.scans.append((time.monotonic(), m)),
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/local_odometry/status', self.on_odometry_health, 1)
        self.create_subscription(Odometry, '/local_odometry/filtered', self.on_fused_motion,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/local_odometry/lidar_odometry',
                                 lambda m: self.raw_poses.append(m),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/local_odometry/predicted_odometry',
                                 lambda m: self.raw_poses.append(m),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        root = Path(str(self.get_parameter('output_dir').value))
        root.mkdir(parents=True, exist_ok=True)
        self.log = (root/f'map_localization_{time.time_ns()}.jsonl').open('x')
        wall_timer(self, .025, self.process)
        wall_timer(self, .025, self.publish_transform)
        wall_timer(self, .2, self.report)
        # The map is immutable and transient-local: late subscribers receive the
        # retained message without repeated raster copies/distance-field rebuilds.
        self.publish_map()

    @staticmethod
    def planar(transform):
        q, t = transform.rotation, transform.translation
        return np.array([t.x, t.y, 2*math.atan2(q.z, q.w)])

    def process(self):
        if not self.odometry_valid:
            return
        # Under load, work on the newest ready scan instead of draining stale fits.
        candidates = reversed(self.scans) if self.use_ekf_motion_prior else self.scans
        for receipt, scan in candidates:
            key = (scan.header.stamp.sec, scan.header.stamp.nanosec)
            if self.last_processed is not None and key <= self.last_processed:
                continue
            if time.monotonic()-receipt > .3:
                self.last_processed = key
                continue
            stamp = rclpy.time.Time.from_msg(scan.header.stamp)
            raw = next((p for p in reversed(self.raw_poses)
                        if p.header.stamp == scan.header.stamp and p.header.frame_id == 'odom'
                        and p.child_frame_id == 'roboracer_1'), None)
            if raw is None and not self.use_ekf_motion_prior:
                continue
            if not self.buffer.can_transform('roboracer_1', 'lidar', stamp):
                continue
            started = time.monotonic()
            try:
                mount = self.planar(self.buffer.lookup_transform(
                    'roboracer_1', 'lidar', stamp).transform)
                if self.use_ekf_motion_prior:
                    raw_base = self.fused_motion.at(stamp.nanoseconds/1e9)
                    if raw_base is None:
                        continue
                else:
                    p, q = raw.pose.pose.position, raw.pose.pose.orientation
                    raw_base = np.array([p.x, p.y, 2*math.atan2(q.z, q.w)])
                raw_sensor = compose(raw_base, mount)
                if self.localizer is None:
                    mount = self.planar(self.buffer.lookup_transform(
                        'roboracer_1', 'lidar', stamp).transform)
                    self.localizer = MapLocalizer(self.matcher, compose(self.initial, mount),
                                                  allow_partial=True,
                                                  translation_innovation_gate=(
                                                      1. if self.use_ekf_motion_prior else .15),
                                                  accept_valid_local_fits=self.race_completion_mode)
                points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                     scan.range_min, scan.range_max)
                # Use continuous raw scan odometry only as an ICP initialization.
                # A lag-smoothing EKF can revise its trajectory, so differences
                # between stored/current EKF poses are not a continuous motion prior.
                result = self.localizer.update(points, raw_sensor)
                self.last_processed = key
                self.quality = {'valid': result.valid, 'reason': result.reason,
                                'residual_m': result.residual_m, 'overlap': result.overlap,
                                'raw_residual_m': result.raw_residual_m,
                                'condition': result.condition,
                                'partial_geometry': result.partial_geometry,
                                'normal_diversity': result.normal_diversity,
                                'normal_diversity_threshold': self.localizer.normal_diversity_threshold,
                                'at_search_bound': result.at_search_bound,
                                'distance_since_full_match_m': self.localizer.partial_distance,
                                'longitudinal_search_radius_m':
                                    self.localizer.longitudinal_radius,
                                'weak_recovery_attempted': self.localizer.recovery_attempted,
                                'weak_recovery_selected': self.localizer.recovery_selected,
                                'predicted_sensor_pose': self.localizer.predicted_pose.tolist(),
                                'matched_sensor_pose': result.motion.tolist(),
                                'raw_sensor_pose': raw_sensor.tolist(),
                                'prior_source': ('integrated_ekf_twist' if self.use_ekf_motion_prior
                                                 else 'raw_scan_odometry'),
                                'innovation_m_rad': self.localizer.innovation,
                                'correction_confirmations': self.localizer.confirmations,
                                'translation_innovation_gate_m': self.localizer.translation_innovation_gate,
                                'post_fit_confirmation_enabled': not self.race_completion_mode,
                                'match_s': time.monotonic()-started,
                                'scan_delivery_age_s': (self.get_clock().now().nanoseconds/1e9
                                                        - stamp.nanoseconds/1e9)}
                if result.valid:
                    # The map pose needs only the rigid mount and raw scan prior.
                    # TF publication may wait for the lagged EKF independently.
                    self.pending_corrections.append((stamp, result.motion.copy()))
                    self.last_good = time.monotonic()-self.quality['scan_delivery_age_s']
                    mount = self.planar(self.buffer.lookup_transform(
                        'roboracer_1', 'lidar', stamp).transform)
                    base = compose(result.motion, inverse(mount))
                    message = PoseWithCovarianceStamped()
                    message.header.frame_id, message.header.stamp = 'map', scan.header.stamp
                    message.pose.pose.position.x, message.pose.pose.position.y = base[:2]
                    message.pose.pose.orientation.z = math.sin(base[2]/2)
                    message.pose.pose.orientation.w = math.cos(base[2]/2)
                    covariance = np.eye(6)*1e6
                    covariance[np.ix_([0, 1, 5], [0, 1, 5])] = (
                        result.covariance+np.diag([.01**2, .01**2, .005**2]))
                    message.pose.covariance = covariance.ravel().tolist()
                    self.pose_pub.publish(message)
            except (TransformException, ValueError) as exc:
                self.quality = {'valid': False, 'reason': str(exc)}
                self.last_processed = key
            # At most one fit per timer tick; discard old backlog instead of
            # running a burst of old updates through the controller's CPU budget.
            break

    def on_fused_motion(self, message):
        if not self.use_ekf_motion_prior or message.child_frame_id != 'roboracer_1':
            return
        velocity = message.twist.twist
        variance = message.twist.covariance[0]
        if (not math.isfinite(variance) or variance < 0
                or (variance >= 1. and not self.race_completion_mode)):
            return
        self.fused_motion.observe(message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                                  [velocity.linear.x, velocity.linear.y, velocity.angular.z])

    def on_odometry_health(self, message):
        state = json.loads(message.data)
        epoch = state.get('epoch')
        if self.epoch is not None and epoch != self.epoch:
            self.initial = self.reset_pose.copy()
            self.localizer, self.correction, self.last_processed = None, None, None
            self.last_good = -math.inf
            self.scans.clear()
            self.raw_poses.clear()
            self.fused_motion = EKFMotionPrior()
            self.pending_corrections.clear()
            self.last_tf_stamp = None
            self.quality = {'valid': False,
                            'reason': 'odometry reset; relocalizing at initial pose'}
        self.epoch = epoch
        # In completion mode, scan-odometry rejection must not veto a fit whose
        # independent EKF prior is available. process() checks its timestamped
        # motion directly; unavailable EKF history simply cannot supply a prior.
        available = (True if self.race_completion_mode else
                     state.get('tracking_valid') or state.get('motion_prediction_valid'))
        self.odometry_valid = bool(available and not state.get('reset_pending'))

    def publish_transform(self):
        for stamp, matched in reversed(self.pending_corrections):
            if self.buffer.can_transform('odom', 'lidar', stamp):
                local = self.planar(self.buffer.lookup_transform('odom', 'lidar', stamp).transform)
                self.correction = compose(matched, inverse(local))
                break
        if self.correction is None:
            return
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.header.stamp = self.get_clock().now().to_msg()
        key = (transform.header.stamp.sec, transform.header.stamp.nanosec)
        if key == self.last_tf_stamp:
            return
        self.last_tf_stamp = key
        transform.transform.translation.x, transform.transform.translation.y = self.correction[:2]
        transform.transform.rotation.z = math.sin(self.correction[2]/2)
        transform.transform.rotation.w = math.cos(self.correction[2]/2)
        self.broadcaster.sendTransform(transform)

    def publish_map(self):
        message = OccupancyGrid()
        message.header.frame_id, message.header.stamp = 'map', self.get_clock().now().to_msg()
        message.info.resolution = self.grid.resolution
        message.info.height, message.info.width = self.grid.free.shape
        message.info.origin.position.x, message.info.origin.position.y = self.grid.origin[:2]
        message.info.origin.orientation.z = math.sin(self.grid.origin[2]/2)
        message.info.origin.orientation.w = math.cos(self.grid.origin[2]/2)
        cells = np.full(self.grid.free.shape, -1, dtype=np.int8)
        cells[self.grid.free], cells[self.grid.occupied] = 0, 100
        message.data = cells.ravel().tolist()
        self.map_pub.publish(message)

    def report(self):
        age = time.monotonic()-self.last_good
        message = dict(self.quality, tracking_valid=bool(age < .3 and self.odometry_valid),
                       correction_age_s=age if math.isfinite(age) else None,
                       backend='scan_to_map', stamp_s=self.get_clock().now().nanoseconds/1e9)
        text = json.dumps(message, allow_nan=False)
        self.status_pub.publish(String(data=text))
        self.log.write(text+'\n')
        self.log.flush()


def main(args=None):
    rclpy.init(args=args)
    node = MapLocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
