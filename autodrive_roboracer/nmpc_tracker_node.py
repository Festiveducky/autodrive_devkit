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
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String, Int32
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException
from scipy.spatial import cKDTree

from autodrive_roboracer.mapping_controller import SpeedController, SpeedConfig
from autodrive_roboracer.mpc_worker import SolverWorker
from autodrive_roboracer.nonlinear_mpc import (
    MPCConfig, integrate, normalized_steering, measured_steering,
)
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import (
    TrackMap, PlanningConfig, load_validated_path, footprint_world, footprint_offsets,
)
from autodrive_roboracer.local_odometry import scan_points


class NMPCTrackerNode(Node):
    def __init__(self):
        super().__init__('nmpc_tracker')
        for name, value in {'map_file': '', 'path_file': '', 'output_dir': '/tmp/nmpc',
                            'enabled': False, 'pace': .6}.items():
            self.declare_parameter(name, value)
        defaults = MPCConfig()
        for f in fields(defaults):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.config = MPCConfig(
            **{f.name: self.get_parameter(f.name).value for f in fields(defaults)})
        self.pace = float(self.get_parameter('pace').value)
        self.map_file = str(self.get_parameter('map_file').value)
        self.path_file = str(self.get_parameter('path_file').value)
        self.vehicle = PlanningConfig()
        if (abs(self.config.lf+self.config.lr-self.vehicle.wheelbase) > 1e-6
                or self.config.steering_limit > self.vehicle.max_steering_angle):
            raise ValueError('MPC and validated planning vehicle geometry disagree')
        self.grid = TrackMap.load(self.map_file)
        path = load_validated_path(self.path_file, self.grid, self.vehicle)
        self.route = RacingReference(path, SpeedLimits(
            maximum=self.pace, friction=self.config.friction,
            acceleration=self.config.acceleration, deceleration=self.config.coast_deceleration))
        if np.max(np.abs(self.route.curvature)) > (
                math.tan(self.config.steering_limit)/(self.config.lf+self.config.lr)):
            raise ValueError('saved path exceeds the configured tracking steering limit')
        self.worker = SolverWorker(self.map_file, self.path_file, self.vehicle, self.config)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, None, spin_thread=True)
        self.speed_loop = SpeedController(SpeedConfig(
            target_speed=self.pace, lateral_acceleration=.8))
        self.enabled = False
        self.fault = None
        self.generation = 0
        self.previous_command = np.zeros(2)
        self.command_history = deque(maxlen=100)
        step_state, step_control = ca.SX.sym('x', 7), ca.SX.sym('u', 2)
        self.predict_step = ca.Function('latency_step', [step_state, step_control], [
            integrate(step_state, step_control, replace(self.config, dt=.025))])
        self.last_solution = None
        self.progress = None
        self.last_tick = time.monotonic()
        self.scan = self.odom = None
        self.scans = deque(maxlen=10)
        self.odom_time = self.scan_time = self.health_time = self.map_time = -math.inf
        self.steer_time = -math.inf
        self.steer = 0.0
        self.health = self.map_health = {}
        self.epoch = None
        self.collisions = None
        self.failures = 0
        self.was_tracking = False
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
            'online_solver': 'one condensed Gauss-Newton SQP/OSQP iteration',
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
        self.create_subscription(Odometry, '/local_odometry/filtered', self.on_odom, 1)
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Float32, '/autodrive/roboracer_1/steering', self.on_steering, 1)
        self.create_subscription(String, '/local_odometry/status', self.on_health, 1)
        self.create_subscription(String, '/mapping_session/status', self.on_map, 1)
        self.create_subscription(
            Int32, '/autodrive/roboracer_1/collision_count', self.on_collision, 1)
        self.create_service(SetBool, '/nmpc/enable', self.enable)
        self.create_timer(.05, self.tick)
        self.get_logger().info('NMPC initializes disabled; source graph/map and geometry verified.')

    def on_odom(self, message):
        self.odom, self.odom_time = message, time.monotonic()

    def on_scan(self, message):
        self.scan, self.scan_time = message, time.monotonic()
        self.scans.append((self.scan_time, message))

    def on_steering(self, message):
        if math.isfinite(message.data):
            self.steer = measured_steering(message.data, self.config)
            self.steer_time = time.monotonic()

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
        self.enabled = False
        self.was_tracking = False
        self.fault = reason
        self.generation += 1
        self.last_solution = None
        self.speed_loop.reset()
        self.publish(0., 0.)

    def enable(self, request, response):
        if not request.data:
            self.stop('disabled by request')
            response.success, response.message = True, 'coasting stop requested'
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
            required = self.vehicle.safety_margin+self.vehicle.localization_margin
            if clearance < required-.001:
                response.success = False
                response.message = (f'initial body clearance {clearance:.3f} m below '
                                    f'{required:.3f} m; reset/relocalize before arming')
                return response
        except (TransformException, ValueError) as exc:
            response.success, response.message = False, str(exc)
            return response
        self.enabled, self.fault, self.progress = True, None, None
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
        oldest = max(now-self.odom_time, now-self.scan_time, now-self.steer_time)
        if oldest > self.config.sensor_timeout:
            return 'stale motion, scan or steering feedback'
        if now-self.health_time > 1 or not self.health.get('tracking_valid'):
            return 'local odometry unavailable'
        if now-self.map_time > .6 or not self.map_health.get('tracking_valid'):
            return 'map localization unavailable'
        if self.map_health.get('mode') != 'localization':
            return 'frozen saved-map localization required for racing path'
        return None

    def state(self):
        transform = self.buffer.lookup_transform('map', 'odom', rclpy.time.Time()).transform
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
            raise ValueError('stale/reversed odometry header')
        c = self.config
        state = np.array([x+c.lr*math.cos(yaw), y+c.lr*math.sin(yaw), yaw,
                          max(0., vx), vy+c.lr*r, r,
                          np.clip(self.steer, -c.steering_limit, c.steering_limit)])
        # Predict to the time this solve's first command can reach the actuator.
        # Use already-published inputs through the known transport-delay queue.
        stamp_s = stamp.sec+stamp.nanosec/1e9
        delay = age+c.prediction_solve_time+c.actuator_delay
        history = list(self.command_history)
        for elapsed in np.arange(0., delay, .025):
            effective_stamp = stamp_s+elapsed-c.actuator_delay
            command = np.zeros(2)
            for sent, prior in reversed(history):
                if sent <= effective_stamp:
                    command = prior
                    break
            state = np.array(self.predict_step(state, command)).ravel()
        return state

    def obstacle_reason(self, state):
        """Check newly observed obstacles along the stopping-distance route preview."""
        scan = None
        for receipt, candidate in reversed(self.scans):
            stamp = rclpy.time.Time.from_msg(candidate.header.stamp)
            if (.05 < time.monotonic()-receipt < self.config.sensor_timeout
                    and self.buffer.can_transform('odom', 'lidar', stamp)):
                scan = candidate
                break
        if scan is None:
            return 'waiting for timestamped obstacle scan'
        local = self.buffer.lookup_transform('odom', 'lidar',
                                             rclpy.time.Time.from_msg(scan.header.stamp)).transform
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
        new = world[self.grid.clearance(world) > .12]
        if not len(new):
            return None
        stopping = state[3]**2/(2*self.config.coast_deceleration)+.35*state[3]+.4
        s = self.progress+np.arange(0, stopping, .08)
        p, h, _, _ = self.route.at(s)
        body = footprint_world(p, h, footprint_offsets(self.vehicle, dense=True))
        distance, _ = cKDTree(new).query(body.reshape(-1, 2))
        if distance.min() < self.vehicle.safety_margin+.04:
            return 'new LiDAR obstacle inside stopping preview'
        return None

    def publish(self, throttle, steering, desired_speed=0.):
        if hasattr(self, 'command_history'):
            command = np.array([desired_speed, steering*self.config.steering_gain])
            if not self.enabled:
                command[:] = 0
            # History and rate constraints describe what was actually requested,
            # including supervisor coasting stops, not the last solver proposal.
            self.previous_command = command
            self.command_history.append((self.get_clock().now().nanoseconds/1e9, command))
        self.steer_pub.publish(Float32(data=float(steering)))
        self.throttle_pub.publish(Float32(data=float(throttle)))

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now-self.last_tick, now
        result = self.worker.poll()
        if self.worker.error:
            self.stop(self.worker.error)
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
        reason = self.fault or 'disabled'
        throttle = steering = speed = tracking_error = desired_speed = 0.0
        obstacle = None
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
                    self.progress, tracking_error, angle_error = self.route.project(
                        rear, state[2], self.progress)
                    body = footprint_world(rear[None, :], state[2:3],
                                           footprint_offsets(self.vehicle, dense=True))
                    if (tracking_error > self.config.maximum_tracking_error
                            or abs(angle_error) > 1.2 or self.grid.clearance(body).min() < .08):
                        self.stop('tracking error or body clearance exceeded')
                        reason = self.fault
                    else:
                        obstacle = self.obstacle_reason(state)
                        if obstacle:
                            self.last_solution = None
                            reason = obstacle
                    if self.enabled and not self.worker.busy and not obstacle:
                        horizon = self.route.horizon(self.progress, self.config.horizon,
                                                     self.config.dt, state[2])
                        self.worker.submit(state, self.previous_command, horizon, self.generation)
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
                            throttle, _ = self.speed_loop.step(speed, delta/.52, 100., dt)
                            steering = normalized_steering(delta, self.config)
                            if desired < .03:
                                throttle = 0.
                            reason = 'tracking'
                    elif self.enabled and not obstacle:
                        reason = 'waiting for valid optimizer result'
                except (TransformException, ValueError) as exc:
                    self.last_solution = None
                    reason = str(exc)
        tracking = self.enabled and reason == 'tracking'
        if self.was_tracking and not tracking:
            self.generation += 1
            self.last_solution = None
        self.was_tracking = tracking
        self.publish(throttle, steering, desired_speed)
        status = {'stamp_s': self.get_clock().now().nanoseconds/1e9, 'enabled': self.enabled,
                  'healthy': self.enabled and reason == 'tracking',
                  'reason': reason, 'fault': self.fault, 'pace_m_s': self.pace,
                  'speed_m_s': speed, 'tracking_error_m': tracking_error,
                  'reference_m_s': (0. if self.last_solution is None
                                    else self.last_solution['command'][0]),
                  'progress_m': self.progress, 'throttle': throttle, 'steering': steering,
                  'solver_ready': self.worker.ready,
                  'solve_s': None if result is None else result.get('solve_s'),
                  'solver_status': (None if self.last_solution is None
                                    else self.last_solution['status']),
                  'observed_map_pose': getattr(self, 'observed_map_pose', None),
                  'predicted_actuation_state': None if state is None else state.tolist(),
                  'model_parameters_are_priors': True}
        text = json.dumps(status, allow_nan=False)
        self.status_pub.publish(String(data=text))
        self.log.write(json.dumps(dict(status, optimizer_result=result), allow_nan=False)+'\n')
        self.log.flush()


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
