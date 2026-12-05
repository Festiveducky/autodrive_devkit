"""Sensor-only map-frame NMPC tracking; defaults disabled and stops on degraded data."""

from dataclasses import fields, replace, asdict
from collections import deque
import json
import math
from pathlib import Path
import signal
import time

import numpy as np
import casadi as ca
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from sensor_msgs.msg import LaserScan, Imu, JointState
from std_msgs.msg import Float32, String, Int32
from std_srvs.srv import SetBool
from rcl_interfaces.msg import SetParametersResult
from tf2_ros import Buffer, TransformListener, TransformException

from autodrive_roboracer.mapping_controller import SpeedController, SpeedConfig
from autodrive_roboracer.mpc_worker import SolverWorker
from autodrive_roboracer.nonlinear_mpc import (
    MPCConfig, rk4_step, normalized_steering, measured_steering, tracking_margins,
    actuator_angle_at,
    coasting_steering,
)
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits, speed_profile, PathProjectionError
from autodrive_roboracer.track_geometry import (
    TrackMap, PlanningConfig, load_validated_path, footprint_world, footprint_offsets,
)
from autodrive_roboracer.local_odometry import scan_points, TimedBuffer
from autodrive_roboracer.geometric_tracker import GeometricTracker, rolling_recovery_reference
from autodrive_roboracer.obstacle_evidence import novel_returns, ObstacleConfirmation
from autodrive_roboracer.coherent_state import propagate_map_pose
from autodrive_roboracer.ros_timing import wall_timer
from autodrive_roboracer.coast_stop import CoastPathStop
from autodrive_roboracer.race_workflow import InitialPathCapture


class NMPCTrackerNode(Node):
    def __init__(self):
        super().__init__('nmpc_tracker')
        for name, value in {'map_file': '', 'path_file': '', 'output_dir': '/tmp/nmpc',
                            'enabled': False, 'pace': .6, 'tracking_backend': 'mpc',
                            'state_source': 'odometry_tf',
                            'use_imu_speed_observer': False,
                            'use_ekf_motion': False,
                            'race_completion_mode': False,
                            'maximum_map_prediction_age': .3,
                            'geometric_curvature_feedforward': False,
                            'geometric_yaw_feedback_gain': 0.0,
                            'geometric_speed_lookahead': .35,
                            'geometric_curve_lookahead_angle': 0.,
                            'geometric_exit_lookahead_gain': 0.,
                            'geometric_feedforward_preview': -1.,
                            'geometric_feedforward_multiplier': 1.0,
                            'continuous_speed_control': False,
                            'speed_throttle_fall_rate': .1,
                            'speed_braking_integral_recovery': False,
                            'speed_maintenance_recovery': False,
                            'speed_limit_corrective_braking': False,
                            'speed_neutral_preview': 0.,
                            'planning_steering_rate_fraction': 1.,
                            'speed_profile_strategy': 'original',
                            'maximum_turn_speed': 12.,
                            'trust_speed_profile': False, 'lidar_obstacle_guard': True,
                            'speed_reference_preview': 0.0}.items():
            self.declare_parameter(name, value)
        defaults = MPCConfig()
        self.trust_speed_profile = bool(self.get_parameter('trust_speed_profile').value)
        self.use_imu_speed_observer = bool(self.get_parameter('use_imu_speed_observer').value)
        self.use_ekf_motion = bool(self.get_parameter('use_ekf_motion').value)
        self.race_completion_mode = bool(self.get_parameter('race_completion_mode').value)
        self.lidar_obstacle_guard = bool(self.get_parameter('lidar_obstacle_guard').value)
        if self.race_completion_mode:
            self.lidar_obstacle_guard = False
        for f in fields(defaults):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.config = MPCConfig(
            **{f.name: self.get_parameter(f.name).value for f in fields(defaults)})
        for name, value in dict(speed_controller='pi', speed_model_drive_gain=274.,
                speed_model_hold_offset=.006, speed_model_hold_slope=.0388,
                speed_model_acceleration_limit=3.5, speed_model_deceleration_limit=7.2,
                speed_model_delay=.08, corner_grip_reserve=False).items():
            self.declare_parameter(name, value)
        self.speed_controller_kind = str(self.get_parameter('speed_controller').value)
        self.speed_response_delay = float(self.get_parameter('speed_model_delay').value)
        self.corner_grip_reserve = bool(self.get_parameter('corner_grip_reserve').value)
        if self.speed_controller_kind not in ('pi', 'inverse_response') or not 0 <= self.speed_response_delay <= .3:
            raise ValueError('invalid racing speed controller or delay')
        self.pace = float(self.get_parameter('pace').value)
        self.speed_preview = float(self.get_parameter('speed_reference_preview').value)
        if not math.isfinite(self.speed_preview) or not 0 <= self.speed_preview <= 1:
            raise ValueError('speed_reference_preview must be within one second')
        self.maximum_pose_age = float(self.get_parameter('maximum_map_prediction_age').value)
        if not self.config.sensor_timeout <= self.maximum_pose_age <= 1.:
            raise ValueError('map prediction age must be within sensor_timeout and one second')
        self.recovering = False
        self.pose_uncertainty = 0.
        self.motion_source = 'wheel'
        self.map_file = str(self.get_parameter('map_file').value)
        self.path_file = str(self.get_parameter('path_file').value)
        from autodrive_roboracer.track_geometry import stored_planning_config
        self.vehicle = stored_planning_config(self.path_file)
        self.preferred_margin, self.hard_margin = tracking_margins(self.vehicle, self.config)
        if (abs(self.config.lf+self.config.lr-self.vehicle.wheelbase) > 1e-6
                or self.config.steering_limit > self.vehicle.max_steering_angle):
            raise ValueError('MPC and validated planning vehicle geometry disagree')
        self.grid = TrackMap.load(self.map_file)
        path = load_validated_path(self.path_file, self.grid, self.vehicle)
        self.route = RacingReference(path, SpeedLimits(
            maximum=self.pace, friction=self.config.friction,
            grip_fraction=self.config.grip_fraction,
            lateral_acceleration=self.config.lateral_acceleration,
            acceleration=self.config.acceleration, deceleration=self.config.coast_deceleration,
            steering_rate=self.config.steering_rate,
            steering_rate_fraction=float(self.get_parameter('planning_steering_rate_fraction').value),
            maximum_turn_speed=float(self.get_parameter('maximum_turn_speed').value),
            wheelbase=self.config.lf+self.config.lr,
            strategy=str(self.get_parameter('speed_profile_strategy').value)))
        # Calculate once. Raising pace beyond this value cannot improve this
        # route under the configured grip/acceleration/actuator envelope.
        self.unrestricted_profile_peak = float(np.max(speed_profile(
            self.route.s, self.route.curvature, self.route.length,
            replace(self.route.limits, maximum=self.config.maximum_speed))))
        self.route.race_completion_mode = self.race_completion_mode
        if self.pace > self.config.maximum_speed:
            raise ValueError('pace exceeds configured vehicle speed limit')
        if np.max(np.abs(self.route.curvature)) > (
                math.tan(self.config.steering_limit)/(self.config.lf+self.config.lr)):
            raise ValueError('saved path exceeds the configured tracking steering limit')
        self.backend = str(self.get_parameter('tracking_backend').value)
        self.state_source = str(self.get_parameter('state_source').value)
        if self.state_source not in ('odometry_tf', 'map_pose'):
            raise ValueError('state_source must be odometry_tf or map_pose')
        if self.backend not in ('mpc', 'pure_pursuit'):
            raise ValueError('tracking_backend must be mpc or pure_pursuit')
        self.worker = (SolverWorker(self.map_file, self.path_file, self.vehicle, self.config)
                       if self.backend == 'mpc' else GeometricTracker(
                           self.route, self.config, trust_speed_profile=self.trust_speed_profile,
                           curve_lookahead_angle=float(
                               self.get_parameter('geometric_curve_lookahead_angle').value),
                           exit_lookahead_gain=float(
                               self.get_parameter('geometric_exit_lookahead_gain').value),
                           curvature_feedforward=bool(
                               self.get_parameter('geometric_curvature_feedforward').value),
                           feedforward_preview=(
                               self.config.actuator_delay+self.config.steering_time_constant
                               if float(self.get_parameter('geometric_feedforward_preview').value) < 0
                               else float(self.get_parameter('geometric_feedforward_preview').value)),
                           yaw_feedback_gain=float(
                               self.get_parameter('geometric_yaw_feedback_gain').value),
                           speed_lookahead=float(
                               self.get_parameter('geometric_speed_lookahead').value),
                           feedforward_multiplier=float(
                               self.get_parameter('geometric_feedforward_multiplier').value)))
        self.stop_path = CoastPathStop(self.route, self.config, feedforward=bool(
            self.get_parameter('geometric_curvature_feedforward').value),
            feedforward_multiplier=float(
                self.get_parameter('geometric_feedforward_multiplier').value),
            speed_lookahead=float(self.get_parameter('geometric_speed_lookahead').value))
        self.stopping = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, None, spin_thread=True)
        self.speed_loop = SpeedController(SpeedConfig(
            target_speed=self.pace, speed_ceiling=self.config.maximum_speed,
            max_throttle=self.config.maximum_throttle,
            throttle_rise_rate=self.config.throttle_rise_rate,
            acceleration=self.config.acceleration,
            coast_deceleration=self.config.coast_deceleration,
            lateral_acceleration=self.config.lateral_acceleration),
            continuous=bool(self.get_parameter('continuous_speed_control').value),
            braking_integral_recovery=bool(
                self.get_parameter('speed_braking_integral_recovery').value),
            throttle_fall_rate=float(self.get_parameter('speed_throttle_fall_rate').value))
        if self.speed_controller_kind == 'inverse_response':
            from autodrive_roboracer.racing_speed_control import RacingSpeedController
            self.speed_loop = RacingSpeedController(self.speed_loop.config,
                drive_gain=float(self.get_parameter('speed_model_drive_gain').value),
                hold_offset=float(self.get_parameter('speed_model_hold_offset').value),
                hold_slope=float(self.get_parameter('speed_model_hold_slope').value),
                acceleration_limit=float(self.get_parameter('speed_model_acceleration_limit').value),
                deceleration_limit=float(self.get_parameter('speed_model_deceleration_limit').value),
                maintenance_recovery=bool(self.get_parameter('speed_maintenance_recovery').value),
                limit_corrective_braking=bool(self.get_parameter('speed_limit_corrective_braking').value),
                neutral_preview=float(self.get_parameter('speed_neutral_preview').value))
        self.enabled = False
        self.startup_capture = None
        self.fault = None
        self.generation = 0
        self.previous_command = np.zeros(2)
        self.command_history = deque(maxlen=100)
        step_state, step_control = ca.SX.sym('x', 7), ca.SX.sym('u', 2)
        step_duration = ca.SX.sym('duration')
        self.predict_step = ca.Function('latency_step',
                                        [step_state, step_control, step_duration], [
                                            rk4_step(step_state, step_control,
                                                     self.config, step_duration)])
        self.last_solution = None
        self.progress = None
        self.last_projection_stamp = self.last_projection_speed = None
        self.projection_failure_since = None
        self.last_tick = time.monotonic()
        self.last_physics_tick = self.get_clock().now().nanoseconds/1e9
        self.heartbeat_command = self.heartbeat_stamp = self.last_status = None
        self.scan = self.odom = None
        self.map_pose = None
        self.map_pose_time = self.wheel_time = -math.inf
        self.map_poses = deque(maxlen=10)
        self.wheel_samples = TimedBuffer(maxlen=100)
        self.fused_speed_samples = TimedBuffer(maxlen=100)
        self.ground_speed_samples = TimedBuffer(maxlen=100)
        self.longitudinal_samples = TimedBuffer(maxlen=150)
        self.yaw_samples = TimedBuffer(maxlen=150)
        self.active_motion_samples = self.wheel_samples
        self.odom_messages = 0
        self.odom_delivery_age = None
        self.scans = deque(maxlen=10)
        self.obstacle_confirmation = ObstacleConfirmation()
        self.odom_time = self.scan_time = self.health_time = self.map_time = -math.inf
        self.steer_time = -math.inf
        self.steer = 0.0
        self.steering_samples = TimedBuffer(maxlen=100)
        self.stamped_steering_seen = False
        self.pending_steering = deque(maxlen=100)
        self.health = self.map_health = {}
        self.epoch = None
        self.collisions = None
        self.failures = 0
        self.was_tracking = False
        self.last_tracking_time, self.last_tracking_steering = None, 0.
        self.duplicate_physics_ticks = 0
        self.last_tracking_stamp = None
        self.filtered_twist = None
        self.twist_time = time.monotonic()
        root = Path(str(self.get_parameter('output_dir').value)).expanduser()
        root.mkdir(parents=True, exist_ok=True)
        token = time.time_ns()
        self.log = (root/f'nmpc_{token}.jsonl').open('x')
        (root/f'nmpc_configuration_{token}.json').write_text(json.dumps({
            'model': asdict(self.config), 'vehicle': asdict(self.vehicle),
            'speed_limits': asdict(self.route.limits), 'map_file': self.map_file,
            'map_sha256': self.grid.source_hash, 'path_file': self.path_file,
            'tracking_backend': self.backend,
            'state_source': self.state_source,
            'online_solver': ('one condensed Gauss-Newton SQP/OSQP iteration'
                              if self.backend == 'mpc' else 'none; geometric comparison'),
            'dynamics_and_friction_are_priors': True}, indent=2)+'\n')
        np.savetxt(root/f'trajectory_{token}.csv', np.column_stack((
            self.route.s, self.route.xy, self.route.heading,
            self.route.curvature, self.route.velocity)), delimiter=',',
            header='s_m,x_m,y_m,heading_rad,curvature_per_m,speed_m_s', comments='')
        self.throttle_pub = self.create_publisher(
            Float32, '/autodrive/roboracer_1/throttle_command', 1)
        self.steer_pub = self.create_publisher(
            Float32, '/autodrive/roboracer_1/steering_command', 1)
        self.status_pub = self.create_publisher(String, '/nmpc/status', 1)
        self.create_subscription(Odometry, '/local_odometry/filtered', self.on_odom,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_map_pose, latest)
        self.create_subscription(TwistWithCovarianceStamped, '/local_odometry/wheel_twist',
                                 self.on_wheel, latest)
        self.create_subscription(TwistWithCovarianceStamped, '/local_odometry/lidar_twist',
                                 self.on_ground_speed, latest)
        self.create_subscription(TwistWithCovarianceStamped, '/local_odometry/longitudinal_twist',
                                 self.on_longitudinal_speed, latest)
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, '/autodrive/roboracer_1/imu', self.on_imu,
                                 qos_profile_sensor_data)
        self.create_subscription(Float32, '/autodrive/roboracer_1/steering', self.on_steering, 1)
        self.create_subscription(JointState, '/autodrive/roboracer_1/steering_state',
                                 self.on_stamped_steering, qos_profile_sensor_data)
        self.create_subscription(String, '/local_odometry/status', self.on_health, 1)
        self.create_subscription(String, '/mapping_session/status', self.on_map, 1)
        self.create_subscription(
            Int32, '/autodrive/roboracer_1/collision_count', self.on_collision, 1)
        self.create_service(SetBool, '/nmpc/enable', self.enable)
        self.create_timer(self.config.control_period, self.tick)
        if self.get_parameter('use_sim_time').value:
            wall_timer(self, .05, self.heartbeat)
        self.add_on_set_parameters_callback(self.update_pace)
        self.get_logger().info('NMPC initializes disabled; source graph/map and geometry verified.')

    def update_pace(self, parameters):
        """Change the velocity envelope between rolling laps; never rebuild geometry."""
        if not parameters:
            return SetParametersResult(successful=True)
        if any(p.name != 'pace' for p in parameters):
            return SetParametersResult(successful=False,
                                       reason='restart disabled tracker for model/config changes')
        pace = float(parameters[-1].value)
        if not math.isfinite(pace) or not 0 < pace <= self.config.maximum_speed:
            return SetParametersResult(successful=False, reason='pace exceeds configured capacity')
        if self.enabled:
            if getattr(self, 'recovering', False):
                return SetParametersResult(successful=False, reason='localization recovery active')
            if pace < self.pace or pace > self.pace+.500001:
                return SetParametersResult(successful=False,
                                           reason='rolling increases are limited to 0.5 m/s; '
                                                  'disable before lowering pace')
            if self.input_health() or self.last_solution is None:
                return SetParametersResult(successful=False, reason='healthy tracking required')
        limits = replace(self.route.limits, maximum=pace)
        self.route.set_limits(limits)
        self.pace = pace
        self.get_logger().info(f'Pace envelope updated to {pace:.2f} m/s; geometry unchanged')
        return SetParametersResult(successful=True)

    def on_odom(self, message):
        self.odom, self.odom_time = message, time.monotonic()
        self.odom_messages += 1
        self.odom_delivery_age = (self.get_clock().now().nanoseconds/1e9
                                  - message.header.stamp.sec-message.header.stamp.nanosec/1e9)
        speed = message.twist.twist.linear.x
        covariance = message.twist.covariance[0]
        if (math.isfinite(speed) and -.1 <= speed <= (
                12. if getattr(self, 'use_ekf_motion', False) else self.config.maximum_speed)
                and math.isfinite(covariance) and covariance >= 0
                and (covariance < 1. or getattr(self, 'race_completion_mode', False))):
            stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
            self.fused_speed_samples.add(stamp, max(0., speed))

    def on_scan(self, message):
        self.scan, self.scan_time = message, time.monotonic()
        self.scans.append((self.scan_time, message))

    def on_map_pose(self, message):
        q = message.pose.pose.orientation
        normalized = abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) < .01
        if (normalized and message.header.frame_id == 'map'
                and np.isfinite(self.pose_values(message)).all()):
            stamp = message.header.stamp
            key = (stamp.sec, stamp.nanosec)
            if self.map_pose is not None:
                last = self.map_pose.header.stamp
                if key <= (last.sec, last.nanosec):
                    return
            self.map_pose, self.map_pose_time = message, time.monotonic()
            self.map_poses.append(message)

    def on_wheel(self, message):
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        if (message.header.frame_id == 'roboracer_1'
                and self.wheel_samples.add(stamp, message.twist.twist.linear.x)):
            self.wheel_time = time.monotonic()

    def on_ground_speed(self, message):
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        speed = message.twist.twist.linear.x
        if (message.header.frame_id == 'roboracer_1' and math.isfinite(speed)
                and -.2 <= speed <= self.config.maximum_speed
                and 0 <= message.twist.covariance[0] < 1.):
            self.ground_speed_samples.add(stamp, max(0., speed))

    def on_longitudinal_speed(self, message):
        if not self.use_imu_speed_observer:
            return
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        speed = message.twist.twist.linear.x
        if (message.header.frame_id == 'roboracer_1' and math.isfinite(speed)
                and 0 <= speed <= 12.
                and 0 <= message.twist.covariance[0] < 1.):
            self.longitudinal_samples.add(stamp, speed)

    @staticmethod
    def pose_values(message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        return np.array([p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))])

    def on_imu(self, message):
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        if message.angular_velocity_covariance[0] != -1 and -.15 <= now-stamp <= .15:
            self.yaw_samples.add(stamp, message.angular_velocity.z)

    def measured_yaw_rate(self):
        now = self.get_clock().now().nanoseconds/1e9
        for stamp, value in reversed(self.yaw_samples.samples):
            if 0 <= now-stamp <= .12:
                return float(value)
        return None

    def on_steering(self, message):
        if self.stamped_steering_seen:
            return
        if math.isfinite(message.data):
            self.steer = measured_steering(message.data, self.config)
            self.steering_samples.add(self.get_clock().now().nanoseconds/1e9, self.steer)
            self.steer_time = time.monotonic()

    def on_stamped_steering(self, message):
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        if (message.header.frame_id != 'roboracer_1' or message.name != ['steering']
                or len(message.position) != 1 or not math.isfinite(message.position[0])
                or abs(message.position[0]) > 1 or not -.3 <= now-stamp <= .3):
            return
        if not self.stamped_steering_seen:
            self.steering_samples.samples.clear()
            self.stamped_steering_seen = True
        self.pending_steering.append((stamp, measured_steering(message.position[0], self.config)))
        self.steer_time = time.monotonic()
        self.flush_steering_feedback(now)

    def flush_steering_feedback(self, now):
        while self.pending_steering and self.pending_steering[0][0] <= now+.005:
            stamp, angle = self.pending_steering.popleft()
            if self.steering_samples.add(stamp, angle):
                self.steer = angle

    def on_health(self, message):
        try:
            state = json.loads(message.data)
            if self.epoch is not None and state.get('epoch') != self.epoch:
                self.stop('odometry epoch changed; restart localization')
            self.epoch = state.get('epoch')
            self.health, self.health_time = state, time.monotonic()
        except ValueError:
            self.health = {}

    def on_map(self, message):
        try:
            self.map_health, self.map_time = json.loads(message.data), time.monotonic()
        except ValueError:
            self.map_health = {}

    def on_collision(self, message):
        if self.collisions is not None and message.data != self.collisions:
            self.stop('collision/reset telemetry changed')
        self.collisions = message.data

    def stop(self, reason):
        physics_now = self.get_clock().now().nanoseconds/1e9
        reset_or_collision = any(word in reason for word in ('collision', 'reset', 'epoch'))
        recent_tracking = (self.last_tracking_stamp is not None
                           and 0 <= physics_now-self.last_tracking_stamp < .2
                           and max(time.monotonic()-self.scan_time,
                                   time.monotonic()-self.steer_time) < self.config.sensor_timeout)
        if reset_or_collision:
            self.stop_path.cancel()
            self.last_tracking_time = self.last_tracking_stamp = None
            self.last_tracking_steering = 0.
        elif recent_tracking or self.stop_path.active:
            self.stop_path.begin(physics_now, self.last_tracking_steering*self.config.steering_gain)
        self.stopping = self.stop_path.active
        self.enabled = False
        self.startup_capture = None
        steer = normalized_steering(self.stop_path.delta, self.config) if self.stopping else 0.
        self.heartbeat_command = (0., steer) if self.stopping else None
        self.heartbeat_stamp = physics_now
        self.was_tracking = False
        self.fault = reason
        self.generation += 1
        self.last_solution = None
        self.speed_loop.reset()
        self.publish(0., steer)

    def enable(self, request, response):
        if not request.data:
            self.stop('disabled by request')
            response.success, response.message = True, 'coasting stop requested'
            return response
        if (getattr(self, 'state_source', '') == 'map_pose'
                and (self.map_pose is None or not self.map_health.get('tracking_valid')
                     or time.monotonic()-self.map_pose_time > self.config.sensor_timeout)):
            response.success, response.message = False, 'fresh localization required for arming'
            return response
        reason = self.input_health()
        if reason or not self.worker.ready:
            response.success, response.message = False, reason or 'solver still initializing'
            return response
        try:
            state = self.state()
            rear = state[:2]-self.config.lr*np.array([math.cos(state[2]), math.sin(state[2])])
            body = footprint_world(rear[None], state[2:3],
                                   footprint_offsets(self.vehicle, dense=True))
            clearance = float(self.grid.clearance(body).min())
            _, required = tracking_margins(self.vehicle, self.config)
            if clearance < required-.001 and not getattr(self, 'race_completion_mode', False):
                response.success = False
                response.message = (f'initial body clearance {clearance:.3f} m below '
                                    f'{required:.3f} m; reset/relocalize before arming')
                return response
            _, initial_error, initial_heading = self.route.project(rear, state[2])
        except (TransformException, ValueError) as exc:
            response.success, response.message = False, str(exc)
            return response
        self.enabled, self.fault, self.progress = True, None, None
        self.rolling_map_state = None
        self.last_projection_stamp = self.last_projection_speed = None
        self.projection_failure_since = None
        self.startup_capture = InitialPathCapture(initial_error, initial_heading)
        self.stop_path.cancel()
        self.stopping = False
        self.heartbeat_command = None
        self.last_tracking_time, self.last_tracking_steering = None, 0.
        self.last_tracking_stamp = None
        self.failures = 0
        self.was_tracking = False
        self.generation += 1
        self.last_solution = None
        self.previous_command[:] = 0
        self.speed_loop.reset()
        response.success, response.message = True, 'NMPC armed'
        return response

    def input_health(self):
        now = time.monotonic()
        age = math.inf
        oldest = max(now-self.scan_time, now-self.steer_time,
                     0. if self.state_source == 'map_pose' else now-self.odom_time)
        if oldest > self.config.sensor_timeout:
            return 'stale motion, scan or steering feedback'
        if getattr(self, 'race_completion_mode', False):
            motion_now = self.get_clock().now().nanoseconds/1e9
            if (not self.fused_speed_samples.samples
                    or not -1e-6 <= motion_now-self.fused_speed_samples.samples[-1][0]
                    <= self.config.sensor_timeout):
                return 'fresh EKF motion unavailable'
            return None
        if self.state_source == 'map_pose':
            age = (math.inf if self.map_pose is None else
                   self.get_clock().now().nanoseconds/1e9
                   - self.map_pose.header.stamp.sec-self.map_pose.header.stamp.nanosec/1e9)
            if age > self.maximum_pose_age:
                return 'stale matched map pose'
            motion_now = self.get_clock().now().nanoseconds/1e9
            if getattr(self, 'use_imu_speed_observer', False):
                if (not self.longitudinal_samples.samples
                        or not -1e-6 <= motion_now-self.longitudinal_samples.samples[-1][0]
                        <= self.config.sensor_timeout):
                    return 'bounded longitudinal velocity unavailable'
            if getattr(self, 'use_ekf_motion', False) and (
                    not self.fused_speed_samples.samples
                    or not -1e-6 <= motion_now-self.fused_speed_samples.samples[-1][0]
                    <= self.config.sensor_timeout):
                return 'fresh EKF motion unavailable'
            alternatives = (self.fused_speed_samples, self.ground_speed_samples)
            if (not getattr(self, 'use_imu_speed_observer', False)
                    and now-self.wheel_time > self.config.sensor_timeout
                    and not any(b.samples and motion_now-b.samples[-1][0]
                                <= self.config.sensor_timeout for b in alternatives)):
                return 'stale wheel velocity'
        motion_bridge = (getattr(self, 'use_imu_speed_observer', False)
                         and self.health.get('motion_prediction_valid'))
        if now-self.health_time > 1 or not (self.health.get('tracking_valid') or motion_bridge):
            return 'local odometry unavailable'
        predicting = (self.state_source == 'map_pose' and self.map_pose is not None
                      and age <= self.maximum_pose_age)
        if (now-self.map_time > .6 or not self.map_health.get('tracking_valid')) and not predicting:
            return 'map localization unavailable'
        if self.map_health.get('mode') != 'localization':
            return 'frozen saved-map localization required for racing path'
        return None

    def state(self):
        if self.state_source == 'map_pose':
            return self.matched_state()
        started = time.monotonic()
        transform = self.buffer.lookup_transform('map', 'odom', rclpy.time.Time()).transform
        lookup_finished = time.monotonic()
        a = 2*math.atan2(transform.rotation.z, transform.rotation.w)
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        yaw = a+math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        x = transform.translation.x+math.cos(a)*p.x-math.sin(a)*p.y
        y = transform.translation.y+math.sin(a)*p.x+math.cos(a)*p.y
        self.observed_map_pose = [x, y, yaw]
        twist = self.odom.twist.twist
        vx, vy, r = twist.linear.x, twist.linear.y, twist.angular.z
        # At walking speed scan-derived lateral velocity is poorly observable.
        # Blend toward the rear-axle no-slip prior used by the low-speed model;
        # retain measured lateral motion progressively as speed increases.
        weight = vx*vx/(vx*vx+self.config.blend_speed**2)
        measurement = np.array([vx, weight*vy, r])
        if not np.isfinite(measurement).all():
            raise ValueError('nonfinite motion estimate')
        now = time.monotonic()
        alpha = 1-math.exp(-max(0., now-self.twist_time)/.15)
        self.filtered_twist = (measurement if self.filtered_twist is None else
                               self.filtered_twist+alpha*(measurement-self.filtered_twist))
        self.twist_time = now
        vx, vy, r = self.filtered_twist
        values = np.array([x, y, yaw, vx, vy, r, self.steer])
        if not np.isfinite(values).all():
            raise ValueError('nonfinite vehicle state')
        stamp = self.odom.header.stamp
        age = self.get_clock().now().nanoseconds/1e9-stamp.sec-stamp.nanosec/1e9
        if not 0 <= age <= self.config.sensor_timeout:
            raise ValueError(f'stale/reversed odometry header: age={age:.6f} s, '
                             f'receipt age={time.monotonic()-self.odom_time:.6f} s, '
                             f'state={time.monotonic()-started:.6f} s, '
                             f'TF={lookup_finished-started:.6f} s')
        c = self.config
        stamp_s = stamp.sec+stamp.nanosec/1e9
        historical_steer = actuator_angle_at(stamp_s, self.steering_samples,
                                             self.command_history, c)
        if historical_steer is None:
            raise ValueError('steering feedback history unavailable at odometry time')
        state = np.array([x+c.lr*math.cos(yaw), y+c.lr*math.sin(yaw), yaw,
                          max(0., vx), vy+c.lr*r, r,
                          np.clip(float(historical_steer), -c.steering_limit, c.steering_limit)])
        # Bring an old sensor sample to NOW. Future input delay is modeled inside
        # the MPC, not by moving the safety supervisor into an uncertain future pose.
        delay = age
        history = list(self.command_history)
        for elapsed in np.arange(0., delay, .025):
            effective_stamp = stamp_s+elapsed-c.actuator_delay
            command = np.zeros(2)
            for sent, prior in reversed(history):
                if sent <= effective_stamp:
                    command = prior
                    break
            step = min(.025, delay-elapsed)
            state = np.array(self.predict_step(state, command, step)).ravel()
        current_steer = actuator_angle_at(self.get_clock().now().nanoseconds/1e9,
                                          self.steering_samples, self.command_history, c)
        if current_steer is None:
            raise ValueError('steering estimate unavailable at current time')
        state[6] = np.clip(current_steer, -c.steering_limit, c.steering_limit)
        return state

    def matched_state(self):
        message = self.map_pose
        if message is None:
            raise ValueError('waiting for matched map pose')
        pose = self.pose_values(message)
        self.observed_map_pose = pose.tolist()
        stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        maximum_age = getattr(self, 'maximum_pose_age', self.config.sensor_timeout)
        samples = self.wheel_samples
        fallback = getattr(self, 'fused_speed_samples', None)
        if (fallback is not None and fallback.samples
                and (not samples.samples
                     or now-samples.samples[-1][0] > self.config.sensor_timeout)):
            samples = fallback
        ground = getattr(self, 'ground_speed_samples', None)
        if ground is not None and ground.samples and now-ground.samples[-1][0] < .2:
            ground_speed = float(ground.samples[-1][1])
            current_speed = float(samples.samples[-1][1]) if samples.samples else 0.
            wheels_fresh = (self.wheel_samples.samples
                            and now-self.wheel_samples.samples[-1][0]
                            <= self.config.sensor_timeout)
            # A low scan-motion estimate is not evidence that a fresh calibrated
            # encoder overestimates speed. Repeated/uneven scan updates can make
            # that substitution dangerously accelerate a moving car. Wheel lock
            # is asymmetric evidence: zero wheels with positive ground motion.
            locked_wheels = current_speed < .1 and ground_speed > .3
            if (not wheels_fresh or getattr(self, 'stopping', False) or locked_wheels):
                samples = ground
        self.motion_source = 'wheel' if samples is self.wheel_samples else 'filtered_odometry'
        if samples is ground:
            self.motion_source = 'scan_ground_speed'
        if getattr(self, 'use_imu_speed_observer', False):
            samples = self.longitudinal_samples
            self.motion_source = 'wheel_scan_imu'
        if getattr(self, 'use_ekf_motion', False):
            samples = self.fused_speed_samples
            self.motion_source = 'ekf_wheel_imu'
        self.active_motion_samples = samples
        map_stamp = stamp
        if getattr(self, 'race_completion_mode', False):
            cache = getattr(self, 'rolling_map_state', None)
            if cache is not None and (map_stamp <= cache['map_stamp'] or now-stamp > maximum_age):
                pose, stamp = cache['pose'], cache['stamp']
            maximum_age = 1.
        rear, speed, rate, delta = propagate_map_pose(
            pose, stamp, now, samples, self.steering_samples,
            self.command_history, self.config, maximum_pose_age=maximum_age,
            yaw_samples=getattr(self, 'yaw_samples', None))
        if getattr(self, 'race_completion_mode', False):
            self.rolling_map_state = dict(pose=rear.copy(), stamp=now, map_stamp=map_stamp)
            self.recovering, self.pose_uncertainty = False, 0.
            return np.r_[rear[:2]+self.config.lr*np.array([math.cos(rear[2]), math.sin(rear[2])]),
                         rear[2], speed, self.config.lr*rate, rate, delta]
        self.recovering = now-stamp > self.config.sensor_timeout
        self.pose_uncertainty = (0. if not self.recovering else
                                 .015+.06*(now-stamp-self.config.sensor_timeout)
                                 + .02*speed*(now-stamp))
        return np.r_[rear[:2]+self.config.lr*np.array([math.cos(rear[2]), math.sin(rear[2])]),
                     rear[2], speed, self.config.lr*rate, rate, delta]

    def queued_inputs(self):
        c = self.config
        count = int(math.floor((c.actuator_delay+c.prediction_solve_time)/c.dt))+1
        now = self.get_clock().now().nanoseconds/1e9
        result = np.zeros((count, 2))
        for k, index in enumerate(range(-count, 0)):
            sample = now+(index+.5)*c.dt+c.prediction_solve_time
            for sent, command in reversed(self.command_history):
                if sent <= sample:
                    result[k] = command
                    break
        return result

    def obstacle_reason(self, state):
        """Check newly observed obstacles along the stopping-distance route preview."""
        if (getattr(self, 'race_completion_mode', False)
                or not getattr(self, 'lidar_obstacle_guard', True)):
            return None
        scan, matched = None, None
        for receipt, candidate in reversed(self.scans):
            stamp = rclpy.time.Time.from_msg(candidate.header.stamp)
            if self.state_source == 'map_pose':
                matched = next((pose for pose in reversed(self.map_poses)
                                if pose.header.stamp == candidate.header.stamp), None)
                if (matched is not None
                        and .05 < time.monotonic()-receipt < self.config.sensor_timeout):
                    scan = candidate
                    break
                if (matched is None and self.map_pose is not None
                        and .05 < time.monotonic()-receipt < self.config.sensor_timeout):
                    anchor_stamp = (self.map_pose.header.stamp.sec
                                    + self.map_pose.header.stamp.nanosec/1e9)
                    scan_stamp = stamp.nanoseconds/1e9
                    samples = self.active_motion_samples
                    try:
                        rear, _, _, _ = propagate_map_pose(
                            self.pose_values(self.map_pose), anchor_stamp, scan_stamp, samples,
                            self.steering_samples, self.command_history, self.config,
                            maximum_pose_age=self.maximum_pose_age,
                            measurement_time_limit=self.get_clock().now().nanoseconds/1e9,
                            yaw_samples=getattr(self, 'yaw_samples', None))
                    except ValueError:
                        continue
                    matched = PoseWithCovarianceStamped()
                    matched.header.stamp, matched.header.frame_id = candidate.header.stamp, 'map'
                    matched.pose.pose.position.x, matched.pose.pose.position.y = rear[:2]
                    matched.pose.pose.orientation.z = math.sin(rear[2]/2)
                    matched.pose.pose.orientation.w = math.cos(rear[2]/2)
                    scan = candidate
                    break
                continue
            if (.05 < time.monotonic()-receipt < self.config.sensor_timeout
                    and self.buffer.can_transform('odom', 'lidar', stamp)):
                scan = candidate
                break
        if scan is None:
            return 'waiting for timestamped obstacle scan'
        if matched is not None:
            local = self.buffer.lookup_transform(
                'roboracer_1', 'lidar', rclpy.time.Time()).transform
            base = self.pose_values(matched)
            a, b = base[2], 2*math.atan2(local.rotation.z, local.rotation.w)
            c, s = math.cos(a), math.sin(a)
            origin = base[:2]+np.array([c*local.translation.x-s*local.translation.y,
                                       s*local.translation.x+c*local.translation.y])
        else:
            local = self.buffer.lookup_transform(
                'odom', 'lidar', rclpy.time.Time.from_msg(scan.header.stamp)).transform
            global_tf = self.buffer.lookup_transform('map', 'odom', rclpy.time.Time()).transform
            a = 2*math.atan2(global_tf.rotation.z, global_tf.rotation.w)
            b = 2*math.atan2(local.rotation.z, local.rotation.w)
            origin = np.array([global_tf.translation.x+math.cos(a)*local.translation.x
                               - math.sin(a)*local.translation.y,
                               global_tf.translation.y+math.sin(a)*local.translation.x
                               + math.cos(a)*local.translation.y])
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        if len(points) < 35:
            return 'insufficient finite obstacle/localization scan'
        rotation = np.array([[math.cos(a+b), -math.sin(a+b)],
                             [math.sin(a+b), math.cos(a+b)]])
        world = points@rotation.T+origin
        # Known map walls already constrain NMPC. Keep only returns inside mapped
        # free space, so wall discretization does not trigger straight-ray corner stops.
        new = novel_returns(self.grid, world, origin,
                            translation_tolerance=(.12+self.vehicle.localization_margin
                                                   + self.pose_uncertainty))
        stopping = state[3]**2/(2*self.config.coast_deceleration)+.55*state[3]+.4
        relevant = self.route.preview_obstacle_points(new, self.progress, stopping, self.vehicle)
        stamp = scan.header.stamp.sec+scan.header.stamp.nanosec/1e9
        if self.obstacle_confirmation.observe(stamp, relevant, origin):
            return 'new LiDAR obstacle inside stopping preview'
        return None

    def publish(self, throttle, steering, desired_speed=0.):
        if hasattr(self, 'command_history'):
            command = np.array([desired_speed, steering*self.config.steering_gain])
            if not self.enabled and not getattr(self, 'stopping', False):
                command[:] = 0
            # History and rate constraints describe what was actually requested,
            # including supervisor coasting stops, not the last solver proposal.
            self.previous_command = command
            self.command_history.append((self.get_clock().now().nanoseconds/1e9, command))
        self.steer_pub.publish(Float32(data=float(steering)))
        self.throttle_pub.publish(Float32(data=float(throttle)))

    def project_current(self, rear, yaw, stamp, speed):
        try:
            result = self.route.project(rear, yaw, self.progress)
        except PathProjectionError:
            previous_stamp = getattr(self, 'last_projection_stamp', None)
            elapsed = 0. if previous_stamp is None else stamp-previous_stamp
            # Reacquire only after a real interruption and a fresh matched pose.
            # Bound progress by plausible travel, proximity, heading and loop size.
            if (self.progress is None or not self.config.sensor_timeout < elapsed <= 1.
                    or self.recovering):
                raise
            prior_speed = getattr(self, 'last_projection_speed', None)
            travel = max(speed, prior_speed or 0.)*elapsed + .5*self.config.acceleration*elapsed**2+.35
            forward = max(1., min(4., self.route.length/4, travel))
            result = self.route.project(rear, yaw, self.progress, forward_limit=forward)
            if result[1] > min(.25, self.config.maximum_tracking_error) or abs(result[2]) > .5:
                raise PathProjectionError('bounded path reacquisition failed proximity/heading checks')
            if self.backend == 'pure_pursuit':
                self.worker.progress, self.worker.generation = result[0], self.generation
                self.worker.speed_samples.clear()
            self.get_logger().info(f'Bounded path reacquisition: {result[0]-self.progress:.3f} m '
                                   f'after {elapsed:.3f} s; tracking error {result[1]:.3f} m')
        self.last_projection_stamp, self.last_projection_speed = stamp, speed
        self.projection_failure_since = None
        return result

    def projection_failed(self, stamp, reason):
        if getattr(self, 'projection_failure_since', None) is None:
            self.projection_failure_since = stamp
        if stamp-self.projection_failure_since >= 1.:
            self.stop('path projection unavailable for 1.0 s; reset/relocalize: '+reason)

    def tick(self):
        now = time.monotonic()
        physics_now = self.get_clock().now().nanoseconds/1e9
        dt = physics_now-self.last_physics_tick
        if dt < -1e-6:
            self.last_physics_tick = physics_now
            self.stop('physics clock reset; restart/relocalize before arming')
            return
        if dt <= 1e-6:
            # A ROS simulation timer can run twice after one /clock update.
            # Reusing this timestamp must not advance the steering/speed ramp or
            # send dt=0 into SpeedController (which deliberately resets on bad dt).
            # The steady heartbeat retains the existing bounded command lease.
            self.duplicate_physics_ticks += 1
            return
        self.flush_steering_feedback(physics_now)
        self.last_physics_tick = physics_now
        self.last_tick = now
        result = self.worker.poll()
        if self.worker.error:
            self.stop(self.worker.error)
        self.accept_result(result, now)
        reason = self.fault or 'disabled'
        throttle = steering = speed = tracking_error = desired_speed = 0.0
        obstacle = None
        profile_speed = None
        state = None
        if self.enabled:
            problem = self.input_health()
            if problem:
                self.last_solution = None
                reason = problem
            else:
                try:
                    state = self.state()
                    rear = state[:2]-self.config.lr * \
                        np.array([math.cos(state[2]), math.sin(state[2])])
                    self.progress, tracking_error, angle_error = NMPCTrackerNode.project_current(
                        self, rear, state[2], physics_now, state[3])
                    self.heading_error = angle_error
                    body = footprint_world(rear[None, :], state[2:3],
                                           footprint_offsets(self.vehicle, dense=True))
                    if (not getattr(self, 'race_completion_mode', False) and (
                            tracking_error > self.config.maximum_tracking_error
                            or abs(angle_error) > 1.2
                            or self.grid.clearance(body).min()
                            < self.hard_margin+self.pose_uncertainty)):
                        self.stop('tracking error or body clearance exceeded')
                        reason = self.fault
                    else:
                        obstacle = self.obstacle_reason(state)
                        if obstacle:
                            self.last_solution = None
                            reason = obstacle
                    if self.enabled and not self.worker.busy and not obstacle:
                        capture_limit = (math.inf if self.startup_capture is None else
                                         self.startup_capture.limit(
                                             physics_now, tracking_error, angle_error,
                                             healthy=not self.recovering))
                        if (getattr(self, 'trust_speed_profile', False)
                                or getattr(self, 'race_completion_mode', False)):
                            capture_limit = math.inf
                        if self.backend == 'pure_pursuit':
                            point, heading, curvature, velocity = self.route.at(self.progress)
                            if not getattr(self, 'trust_speed_profile', False):
                                velocity = self.route.preview_speed(
                                    self.progress, state[3], self.speed_preview)
                            profile_speed = float(velocity)
                            velocity = min(velocity, capture_limit)
                            if self.recovering and not getattr(self, 'trust_speed_profile', False):
                                # Coast requests are not physical velocity resets.
                                # Permit a rolling restart, bounded by the profile
                                # and measured speed, without accelerating recovery.
                                velocity = rolling_recovery_reference(
                                    velocity, self.previous_command[0], state[3])
                            horizon = np.array([[*point, float(heading), float(velocity),
                                                 float(curvature)]])
                            queued = None
                        else:
                            queued = self.queued_inputs()
                            horizon = self.route.horizon(self.progress, self.config.horizon,
                                                         self.config.dt, state[2], state[3],
                                                         self.previous_command[0],
                                                         self.config.speed_time_constant,
                                                         self.config.actuator_delay
                                                         + self.config.prediction_solve_time,
                                                         queued[:, 0])
                            horizon[:, 3] = np.minimum(horizon[:, 3], capture_limit)
                        if self.backend == 'pure_pursuit':
                            self.worker.submit(state, self.previous_command, horizon,
                                               self.generation, queued,
                                               measured_yaw_rate=self.measured_yaw_rate(),
                                               steering_dt=min(dt, self.config.sensor_timeout))
                            result = self.worker.poll()
                            self.accept_result(result, time.monotonic())
                        else:
                            self.worker.submit(state, self.previous_command, horizon,
                                               self.generation, queued)
                    if self.enabled and self.last_solution is not None and not obstacle:
                        lease = self.config.solve_deadline+self.config.dt+.05
                        if now-self.last_solution['sent'] > lease:
                            self.last_solution = None
                            reason = 'optimizer command lease expired'
                        else:
                            desired, delta = self.last_solution['command']
                            desired_speed = desired
                            speed = state[3]
                            self.speed_loop.config.target_speed = max(.01, desired)
                            speed_options = {}
                            if getattr(self, 'speed_controller_kind', 'pi') == 'inverse_response':
                                speed_options['trajectory_acceleration'] = self.route.acceleration_at(
                                    self.progress+max(0., speed)*self.speed_response_delay)
                                if self.corner_grip_reserve:
                                    _, _, local_curvature, _ = self.route.at(self.progress)
                                    speed_options['lateral_acceleration'] = max(
                                        speed*speed*abs(local_curvature), abs(speed*state[5]))
                            throttle, _ = self.speed_loop.step(speed, delta/.52, 100., dt,
                                trust_target=getattr(self, 'trust_speed_profile', False),
                                envelope_target=True, **speed_options)
                            steering = normalized_steering(delta, self.config)
                            if desired < .03:
                                throttle = 0.
                            reason = 'tracking'
                    elif self.enabled and not obstacle:
                        reason = 'waiting for valid optimizer result'
                except (TransformException, ValueError) as exc:
                    self.last_solution = None
                    reason = str(exc)
                    if isinstance(exc, PathProjectionError):
                        NMPCTrackerNode.projection_failed(self, physics_now, reason)
                        reason = self.fault or reason
        if self.stopping and not self.enabled:
            try:
                if self.input_health():
                    raise ValueError('stopping motion unavailable')
                state = self.state()
                # A stopped encoder is not proof the chassis has stopped. Keep
                # steering while either independent scan/fused ground motion says
                # the body is rolling; throttle remains exactly zero.
                stop_speed = state[3]
                for buffer in (self.ground_speed_samples, self.fused_speed_samples):
                    if buffer.samples and physics_now-buffer.samples[-1][0] < .3:
                        stop_speed = max(stop_speed, float(buffer.samples[-1][1]))
                state[3] = speed = stop_speed
                delta = self.stop_path.step(state, physics_now, self.generation)
                steering = normalized_steering(delta, self.config)
                reason = 'coasting on path after stop request'
            except (TransformException, ValueError):
                fresh = max(now-self.scan_time, now-self.steer_time) < self.config.sensor_timeout
                steering = normalized_steering(self.stop_path.hold(physics_now, fresh), self.config)
                reason = 'bounded stopping steering hold'
            self.stopping = self.stop_path.active
        tracking = self.enabled and reason == 'tracking'
        if tracking:
            self.last_tracking_time, self.last_tracking_steering = now, steering
            self.last_tracking_stamp = physics_now
        elif not self.stopping:
            header_age = ((self.odom_delivery_age or 0.)+now-self.odom_time)
            fresh = (self.health.get('tracking_valid')
                     and 0 <= header_age < self.config.sensor_timeout
                     and max(now-self.odom_time, now-self.scan_time,
                             now-self.steer_time) < self.config.sensor_timeout)
            steering = coasting_steering(self.enabled, fresh, self.last_tracking_time, now,
                                         self.last_tracking_steering)
            throttle = 0.
        if self.was_tracking and not tracking:
            self.generation += 1
            self.last_solution = None
        self.was_tracking = tracking
        self.publish(throttle, steering, desired_speed)
        self.heartbeat_command = (throttle, steering) if tracking or self.stopping else None
        self.heartbeat_stamp = physics_now
        solution = self.last_solution or {}
        longitudinal = getattr(self, 'longitudinal_samples', None)
        speed_measurement_age = (None if longitudinal is None or not longitudinal.samples else
                                 physics_now-longitudinal.samples[-1][0])
        steering_samples = getattr(self, 'steering_samples', None)
        feedback_angle = feedback_rate = None
        if steering_samples is not None and steering_samples.samples:
            feedback_angle = float(steering_samples.samples[-1][1])
            if len(steering_samples.samples) > 1:
                first, last = steering_samples.samples[-2], steering_samples.samples[-1]
                if last[0] > first[0]:
                    feedback_rate = float((last[1]-first[1])/(last[0]-first[0]))
        status = {'stamp_s': self.get_clock().now().nanoseconds/1e9, 'enabled': self.enabled,
                  'healthy': self.enabled and reason == 'tracking' and not self.recovering,
                  'stopping_on_path': self.stopping,
                  'localization_recovery': self.recovering,
                  'startup_path_acquisition': bool(self.startup_capture
                                                   and self.startup_capture.active),
                  'pose_uncertainty_radius_m': self.pose_uncertainty,
                  'motion_source': self.motion_source,
                  'corrected_speed_input_age_s': speed_measurement_age,
                  'ekf_predicting_without_speed_input': bool(getattr(self, 'use_ekf_motion', False)
                      and (speed_measurement_age is None or speed_measurement_age > .15)),
                  'tracking_backend': self.backend,
                  'state_source': self.state_source,
                  'coasting_steering_hold': bool(not tracking and steering != 0.),
                  'odometry_messages': self.odom_messages,
                  'odometry_delivery_age_s': self.odom_delivery_age,
                  'odometry_receipt_age_s': (None if self.odom is None else
                                             time.monotonic()-self.odom_time),
                  'map_pose_receipt_age_s': (
                      None if self.map_pose is None else time.monotonic()-self.map_pose_time),
                  'wheel_receipt_age_s': (
                      None if not self.wheel_samples.samples else time.monotonic()-self.wheel_time),
                  'reason': reason, 'fault': self.fault, 'pace_m_s': self.pace,
                  'route_length_m': self.route.length,
                  'unrestricted_profile_peak_m_s': self.unrestricted_profile_peak,
                  'speed_m_s': speed, 'tracking_error_m': tracking_error,
                  'heading_error_rad': getattr(self, 'heading_error', None),
                  'control_dt_s': dt,
                  'duplicate_physics_ticks': self.duplicate_physics_ticks,
                  'speed_loop_reference_m_s': self.speed_loop.reference,
                  'speed_loop_integral': self.speed_loop.integral,
                  'speed_controller': getattr(self, 'speed_controller_kind', 'pi'),
                  'profile_acceleration_m_s2': getattr(self.speed_loop, 'feedforward_acceleration', None),
                  'requested_acceleration_m_s2': getattr(self.speed_loop, 'requested_acceleration', None),
                  'profile_speed_reference_m_s': profile_speed,
                  'measured_motion_speed_m_s': None if state is None else float(state[3]),
                  'trust_speed_profile': bool(getattr(self, 'trust_speed_profile', False)),
                  'use_imu_speed_observer': bool(getattr(self, 'use_imu_speed_observer', False)),
                  'use_ekf_motion': bool(getattr(self, 'use_ekf_motion', False)),
                  'race_completion_mode': bool(getattr(self, 'race_completion_mode', False)),
                  'lidar_obstacle_guard_enabled': bool(getattr(self, 'lidar_obstacle_guard', True)),
                  'input_ready': self.input_health() is None,
                  'speed_preview_s': self.speed_preview,
                  'predicted_yaw_rate_rad_s': None if state is None else float(state[5]),
                  'kinematic_yaw_rate_rad_s': (
                      None if state is None else
                      float(state[3]*math.tan(state[6])/(self.config.lf+self.config.lr))),
                  'reference_m_s': (0. if self.last_solution is None
                                    else self.last_solution['command'][0]),
                  'progress_m': self.progress, 'throttle': throttle, 'steering': steering,
                  'steering_requested_rad': solution.get('steering_requested_rad'),
                  'steering_commanded_rad': steering*self.config.steering_gain,
                  'steering_feedback_rad': feedback_angle,
                  'steering_feedback_rate_rad_s': feedback_rate,
                  'planning_steering_rate_rad_s': self.route.limits.steering_rate*self.route.limits.steering_rate_fraction,
                  'steering_slew_interval_s': solution.get('steering_slew_interval_s'),
                  'geometric_steering_rad': solution.get('geometric_steering_rad'),
                  'yaw_steering_correction_rad': solution.get('yaw_steering_correction_rad'),
                  'measured_yaw_rate_rad_s': solution.get('measured_yaw_rate_rad_s'),
                  'steering_speed_m_s': solution.get('steering_speed_m_s'),
                  'lookahead_m': solution.get('lookahead_m'),
                  'nominal_lookahead_m': solution.get('nominal_lookahead_m'),
                  'exit_lookahead_fraction': solution.get('exit_lookahead_fraction'),
                  'feedforward_multiplier': solution.get('feedforward_multiplier'),
                  'feedforward_curvature_1_m': solution.get('feedforward_curvature_1_m'),
                  'feedback_curvature_1_m': solution.get('feedback_curvature_1_m'),
                  'steering_angle_limit_active': solution.get('steering_angle_limit_active'),
                  'steering_rate_limit_active': solution.get('steering_rate_limit_active'),
                  'solver_ready': self.worker.ready,
                  'solve_s': None if result is None else result.get('solve_s'),
                  'solver_status': (None if self.last_solution is None
                                    else self.last_solution['status']),
                  'observed_map_pose': getattr(self, 'observed_map_pose', None),
                  'predicted_actuation_state': None if state is None else state.tolist(),
                  'estimated_map_pose': (None if state is None else
                                         [float(state[0]-self.config.lr*math.cos(state[2])),
                                          float(state[1]-self.config.lr*math.sin(state[2])),
                                          float(state[2])]),
                  'state_time_basis': ('matched map pose + measured motion to current time'
                                       if self.state_source == 'map_pose' else
                                       'current time; future input delay modeled in MPC'
                                       if self.backend == 'mpc' else
                                       'current time; geometric lookahead comparison'),
                  'model_parameters_are_priors': True}
        text = json.dumps(status, allow_nan=False)
        self.last_status = status
        self.status_pub.publish(String(data=text))
        self.log.write(json.dumps(dict(status, optimizer_result=result), allow_nan=False)+'\n')
        self.log.flush()

    def heartbeat(self):
        """Refresh the wall-clock command lease without advancing physics/model time."""
        now = time.monotonic()
        physics_now = self.get_clock().now().nanoseconds/1e9
        valid = ((self.enabled or getattr(self, 'stopping', False))
                 and self.heartbeat_command is not None
                 and self.heartbeat_stamp is not None
                 and 0 <= physics_now-self.heartbeat_stamp <= .15
                 and max(now-self.scan_time, now-self.steer_time) < self.config.sensor_timeout)
        throttle, steering = self.heartbeat_command if valid else (0., 0.)
        self.throttle_pub.publish(Float32(data=float(throttle)))
        self.steer_pub.publish(Float32(data=float(steering)))
        if self.last_status is not None:
            fault = getattr(self, 'fault', None)
            status = dict(self.last_status, enabled=self.enabled, fault=fault,
                          stamp_s=physics_now, heartbeat=True)
            if not valid:
                status.update(healthy=False,
                              reason=fault or 'waiting for fresh physical control step')
            self.status_pub.publish(String(data=json.dumps(status, allow_nan=False)))

    def accept_result(self, result, now):
        if result is not None and result.get('generation') == self.generation:
            if result['valid'] and now-result['sent'] < .30:
                self.last_solution = result
                self.previous_command = np.array(result['command'])
                self.failures = 0
            else:
                # A rejected candidate cannot renew the last validated command.
                # Keep its existing bounded lease through a single missed solve.
                self.failures += 1
                if self.failures >= 3:
                    self.stop('repeated invalid MPC result: '+result['status'])


def main(args=None):
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = NMPCTrackerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.publish(0, 0)
            node.worker.close()
            node.log.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
