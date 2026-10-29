"""Slow exploration driver with measured speed and sensor/SLAM health gates."""

import json
import math
from pathlib import Path
import signal
import time
from dataclasses import replace

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from std_srvs.srv import SetBool, Trigger

from autodrive_roboracer.gap_controller import ControllerConfig
from autodrive_roboracer.mapping_gap import compute_mapping_command, arc_clearance
from autodrive_roboracer.mapping_controller import SpeedConfig, SpeedController, conservative_scan
from autodrive_roboracer.track_geometry import PlanningConfig


class MappingControllerNode(Node):
    """Reuse clearance-aware gap steering; replace open-loop throttle with speed PI."""

    def __init__(self):
        super().__init__('mapping_controller')
        for key, value in {'enabled': False, 'require_slam': True,
                           'wall_clearance': 0.25,
                           'handoff_body_margin': .08,
                           'output_dir': str(Path.home() / 'roboracer_mapping')}.items():
            self.declare_parameter(key, value)
        defaults = SpeedConfig()
        for key, value in vars(defaults).items():
            self.declare_parameter(key, value)
        self.speed_loop = SpeedController(SpeedConfig(**{
            key: float(self.get_parameter(key).value) for key in vars(defaults)}))
        self.enabled = bool(self.get_parameter('enabled').value)
        self.finishing = False
        self.handoff_preparing = False
        self.handoff_steering = None
        self.handoff_steering_time = -math.inf
        self.normal_speed_config = self.speed_loop.config
        self.require_slam = bool(self.get_parameter('require_slam').value)
        self.steering_config = ControllerConfig(
            clearance=float(self.get_parameter('wall_clearance').value),
            min_lookahead=.45, max_lookahead=1.0)
        vehicle = PlanningConfig()
        margin = float(self.get_parameter('handoff_body_margin').value)
        if not math.isfinite(margin) or margin < vehicle.safety_margin:
            raise ValueError('handoff margin must preserve physical body safety')
        self.handoff_steering_config = replace(
            self.steering_config, clearance=vehicle.body_half_width+margin)
        self.scan = self.odom = None
        self.filtered_speed = None
        self.scan_time = self.odom_time = self.health_time = -math.inf
        self.health = {}
        self.map_health = {}
        self.map_health_time = -math.inf
        self.previous_angle = 0.0
        self.last_steering = 0.0
        self.disabled_at = -math.inf
        self.last_tick = time.monotonic()
        self.last_epoch = None
        root = Path(str(self.get_parameter('output_dir').value)).expanduser()
        root.mkdir(parents=True, exist_ok=True)
        self.log = (root / f'control_{time.time_ns()}.jsonl').open('x')
        self.throttle_pub = self.create_publisher(
            Float32, '/autodrive/roboracer_1/throttle_command', 1)
        self.steering_pub = self.create_publisher(
            Float32, '/autodrive/roboracer_1/steering_command', 1)
        self.status_pub = self.create_publisher(String, '/mapping_controller/status', 1)
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/local_odometry/filtered', self.on_odom, 1)
        self.create_subscription(String, '/local_odometry/status', self.on_health, 1)
        self.create_subscription(String, '/mapping_session/status', self.on_map_health, 1)
        self.create_service(SetBool, '/mapping_controller/enable', self.enable)
        self.create_service(Trigger, '/mapping_controller/finish', self.finish)
        self.create_service(Trigger, '/mapping_controller/prepare_handoff', self.prepare_handoff)
        self.create_subscription(Float32, '/mapping_controller/handoff_steering',
                                 self.on_handoff_steering, 1)
        self.create_service(SetBool, '/mapping_controller/require_slam', self.require_map)
        self.create_timer(0.05, self.tick)

    def on_scan(self, msg):
        self.scan, self.scan_time = conservative_scan(msg), time.monotonic()

    def on_odom(self, msg):
        now = time.monotonic()
        raw = msg.twist.twist.linear.x
        if not math.isfinite(raw):
            return
        dt = now - self.odom_time
        if self.filtered_speed is None or dt > 0.3:
            self.filtered_speed = raw
        else:
            alpha = dt / (self.speed_loop.config.speed_filter_time_constant + dt)
            self.filtered_speed += alpha * (raw - self.filtered_speed)
        self.odom, self.odom_time = msg, now

    def on_health(self, msg):
        try:
            health = json.loads(msg.data)
            epoch = health.get('epoch')
            if self.last_epoch is not None and epoch != self.last_epoch:
                self.enabled = False
                self.speed_loop.reset()
            self.last_epoch = epoch
            self.health, self.health_time = health, time.monotonic()
        except (ValueError, TypeError):
            self.health = {}

    def enable(self, request, response):
        self.enabled = request.data
        self.finishing = False
        self.handoff_preparing = False
        self.speed_loop.config = self.normal_speed_config
        self.speed_loop.reset()
        if not self.enabled:
            self.disabled_at = time.monotonic()
            self.publish(0, self.last_steering if abs(self.filtered_speed or 0.) > .15 else 0.)
        response.success = True
        response.message = 'armed; waiting for healthy inputs' if self.enabled else 'coasting stop'
        return response

    def on_map_health(self, msg):
        try:
            self.map_health = json.loads(msg.data)
            self.map_health_time = time.monotonic()
        except (ValueError, TypeError):
            self.map_health = {}

    def finish(self, request, response):
        """Latch zero throttle while retaining fresh reactive steering to rest."""
        self.finishing = True
        self.coast_steering = self.last_steering
        self.speed_loop.reset()
        self.publish(0., self.last_steering)
        response.success, response.message = True, 'mapping complete; steering while coasting to rest'
        return response

    def prepare_handoff(self, request, response):
        self.handoff_preparing = True
        self.finishing = False
        self.handoff_steering = None
        self.handoff_steering_time = -math.inf
        self.speed_loop.config = replace(self.normal_speed_config, target_speed=.35)
        self.speed_loop.reset(self.filtered_speed or 0.)
        response.success, response.message = True, 'positioning for a clear stop at 0.35 m/s'
        return response

    def on_handoff_steering(self, message):
        value = float(message.data)
        self.handoff_steering = value if math.isfinite(value) and abs(value) <= 1 else None
        self.handoff_steering_time = time.monotonic()

    def require_map(self, request, response):
        """Allow enabling map checks while moving; disabling requires a stopped driver."""
        if not request.data and self.enabled:
            response.success, response.message = False, 'disable driver before relaxing map gate'
        else:
            self.require_slam = request.data
            response.success, response.message = True, 'map requirement updated'
        return response

    def publish(self, throttle, steering):
        self.steering_pub.publish(Float32(data=float(steering)))
        self.throttle_pub.publish(Float32(data=float(throttle)))

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        reason = 'driving'
        throttle = steering = reference = speed = 0.0
        clearance = None
        if self.filtered_speed is not None:
            speed = self.filtered_speed
        healthy = self.enabled
        if not healthy:
            reason = 'disabled'
            if (not self.enabled and abs(speed) > .15 and now-self.disabled_at < 3.
                    and now-self.scan_time < .3 and now-self.odom_time < .3):
                steering = self.last_steering
                reason = 'coasting with steering hold'
        elif now - self.scan_time > 0.3 or now - self.odom_time > 0.3:
            healthy, reason = False, 'stale scan or velocity'
        elif now - self.health_time > 1.0 or not self.health.get('tracking_valid', False):
            healthy, reason = False, 'odometry tracking unavailable'
        elif self.require_slam:
            if (now - self.map_health_time > 0.6
                    or not self.map_health.get('tracking_valid', False)):
                healthy, reason = False, 'scan/map agreement unavailable'
        if healthy:
            command = compute_mapping_command(
                self.scan, self.steering_config, self.previous_angle)
            if self.handoff_preparing and not self.finishing and abs(speed) <= .45:
                if self.handoff_steering is None or now-self.handoff_steering_time > .3:
                    command.reason = 'waiting for fresh parking steering'
                else:
                    distance = arc_clearance(self.scan, self.handoff_steering,
                                             self.handoff_steering_config, horizon=1.2)
                    if distance <= .55:
                        command.reason = 'parking arc blocked by LiDAR'
                    else:
                        command.steering = self.handoff_steering
                        command.path_clearance = distance
                        command.reason = 'driving'
            self.previous_angle = command.target_angle
            steering = command.steering
            clearance = command.path_clearance
            healthy = command.reason == 'driving'
            reason = command.reason
            throttle, reference = self.speed_loop.step(
                speed, steering, clearance,
                dt, healthy)
            if healthy and reference < 0.05:
                reason = 'clearance speed limit'
            elif healthy and speed > reference + 0.25:
                reason = 'overspeed coasting'
        else:
            # Still request zero on unhealthy data. Resume from measured rolling
            # speed instead of repeatedly restarting an acceleration ramp at rest.
            previous_throttle = self.speed_loop.previous_throttle
            self.speed_loop.reset(speed if self.enabled else 0.0)
            if self.enabled:
                self.speed_loop.previous_throttle = previous_throttle
        if self.finishing:
            throttle = reference = 0.
            self.speed_loop.reset()
            if healthy:
                if self.handoff_preparing:
                    steering = self.coast_steering
                reason = 'mapping complete; coasting to rest'
        self.last_steering = steering
        self.publish(throttle, steering)
        record = {'stamp_s': self.get_clock().now().nanoseconds / 1e9,
                  'enabled': self.enabled, 'healthy': healthy, 'reason': reason,
                  'speed_m_s': speed, 'reference_m_s': reference,
                  'raw_speed_m_s': None if self.odom is None else self.odom.twist.twist.linear.x,
                  'throttle': throttle, 'steering': steering}
        record['clearance_m'] = clearance
        record['handoff_preparing'] = self.handoff_preparing
        text = json.dumps(record, allow_nan=False)
        self.status_pub.publish(String(data=text))
        self.log.write(text + '\n')
        self.log.flush()


def main(args=None):
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = MappingControllerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.publish(0, 0)
            node.log.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
