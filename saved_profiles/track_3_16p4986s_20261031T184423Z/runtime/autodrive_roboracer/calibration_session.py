"""User-started calibration session: own bridge/frontend, record, pulse, coast."""
import csv
from dataclasses import asdict
import json
import math
from pathlib import Path
import signal
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu, JointState
from std_msgs.msg import Float32, String

from autodrive_roboracer.acceleration_calibration import (
    AccelerationCalibration, CalibrationConfig, straight_clearance,
)
from autodrive_roboracer.race_session_node import RaceSession


def stamp(message):
    return message.header.stamp.sec+message.header.stamp.nanosec/1e9


def safe_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: safe_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [safe_json(v) for v in value]
    return value


def trial_summary(rows, policy):
    """Report measured coast slopes for review; never change controller limits."""
    estimates = {}
    for source in ('wheel', 'lidar', 'motion', 'evaluation'):
        selected, seen = [], set()
        for row in rows:
            t, speed = row.get(source+'_stamp_s'), row.get(source+'_speed_m_s')
            if (row['phase'] != 'coasting' or t is None or speed is None or t in seen
                    or row.get('applied_throttle') is None or abs(row['applied_throttle']) > .005
                    or abs(row.get('yaw_rate_rad_s') or 0.) > .1):
                continue
            seen.add(t)
            selected.append((t, speed))
        slopes = []
        for i, (t, speed) in enumerate(selected):
            for later, end_speed in selected[i+1:]:
                dt = later-t
                if dt > .5:
                    break
                if .2 <= dt <= .5 and speed > .5 and end_speed > .1:
                    slopes.append((speed-end_speed)/dt)
                    break
        span = selected[-1][0]-selected[0][0] if selected else 0.
        estimates[source] = dict(unique_samples=len(selected), duration_s=span,
            median_deceleration_m_s2=statistics.median(slopes) if slopes else None,
            usable_for_review=bool(policy.phase == 'completed' and len(slopes) >= 5 and span >= .5),
            evaluation_only=source == 'evaluation')
    return dict(phase=policy.phase, reason=policy.reason, configuration=asdict(policy.config),
        peak_measured_speed_m_s=policy.peak_speed, estimated_travel_m=policy.distance,
        target_reached=policy.peak_speed >= policy.config.target_speed,
        coast_estimates=estimates, limits_automatically_changed=False,
        limitation='Single straight trial; wheel slip, timing and sensor agreement require review. '
                   'Evaluation truth is logged only and never used to command the car.')


class CalibrationSession(Node):
    start = RaceSession.start
    stop_child = RaceSession.stop

    def __init__(self):
        super().__init__('acceleration_calibration')
        self.declare_parameter('output_dir', str(Path.home()/'roboracer_calibration'/str(time.time_ns())))
        self.declare_parameter('target_speed', 3.)
        self.policy = AccelerationCalibration(CalibrationConfig(
            target_speed=float(self.get_parameter('target_speed').value)))
        self.root = Path(str(self.get_parameter('output_dir').value)).expanduser().resolve()
        self.root.mkdir(parents=True, exist_ok=False)
        self.share = Path(get_package_share_directory('autodrive_roboracer'))
        self.children, self.generations = {}, {}
        self.latest, self.receipts, self.stamps = {}, {}, {}
        self.samples, self.last_phase = [], None
        self.log = (self.root/'telemetry.jsonl').open('x')
        self.csv_file = (self.root/'samples.csv').open('x', newline='')
        self.csv = None
        self.started = time.monotonic()
        self.last_print = self.last_tick_wall = self.terminal_since = None
        prefix = '/autodrive/roboracer_1/'
        self.throttle_pub = self.create_publisher(Float32, prefix+'throttle_command', 1)
        self.steering_pub = self.create_publisher(Float32, prefix+'steering_command', 1)
        self.subscriptions_kept = [
            self.create_subscription(LaserScan, prefix+'lidar', self.on_scan, qos_profile_sensor_data),
            self.create_subscription(Imu, prefix+'imu', self.on_imu, qos_profile_sensor_data),
            self.create_subscription(String, prefix+'lap_state', self.on_lap, 1),
            self.create_subscription(String, prefix+'command_status', self.on_gate, 1),
            self.create_subscription(Odometry, prefix+'odom', self.on_truth, 1),
        ]
        for key in ('throttle', 'steering'):
            self.subscriptions_kept.append(self.create_subscription(Float32, prefix+key,
                lambda msg, k=key: self.receive(k, float(msg.data)), 1))
        for key in ('wheel', 'lidar', 'motion'):
            self.subscriptions_kept.append(self.create_subscription(TwistWithCovarianceStamped,
                '/local_odometry/'+('longitudinal' if key == 'motion' else key)+'_twist',
                lambda msg, k=key: self.on_speed(k, msg), 1))
        for key in ('left', 'right'):
            self.subscriptions_kept.append(self.create_subscription(JointState, prefix+key+'_encoder',
                lambda msg, k=key: self.record(k+'_encoder', stamp(msg), positions=list(msg.position)),
                qos_profile_sensor_data))
        self.record('configuration', None, settings=asdict(self.policy.config),
                    meters_per_encoder_unit=.059, track_geometry_not_modified=True)

    def record(self, stream, sensor_stamp, **values):
        row = safe_json(dict(stream=stream, sensor_stamp_s=sensor_stamp,
                             receipt_monotonic_s=time.monotonic(), **values))
        self.log.write(json.dumps(row, allow_nan=False)+'\n')
        self.log.flush()

    def receive(self, key, value, sensor_stamp=None):
        self.latest[key], self.receipts[key], self.stamps[key] = value, time.monotonic(), sensor_stamp
        self.record(key, sensor_stamp, value=value)

    def on_scan(self, msg):
        self.receive('clearance', straight_clearance(msg.ranges, msg.angle_min,
            msg.angle_increment, msg.range_min, msg.range_max), stamp(msg))
        self.record('raw_scan', stamp(msg), ranges=[float(v) if math.isfinite(v) else str(v)
            for v in msg.ranges], angle_min=msg.angle_min, angle_increment=msg.angle_increment,
            range_min=msg.range_min, range_max=msg.range_max)

    def on_imu(self, msg):
        self.receive('yaw_rate', float(msg.angular_velocity.z), stamp(msg))
        self.record('imu', stamp(msg), angular_velocity=[msg.angular_velocity.x,
            msg.angular_velocity.y, msg.angular_velocity.z], linear_acceleration=[
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])

    def on_speed(self, key, msg):
        if msg.header.frame_id == 'roboracer_1' and math.isfinite(msg.twist.twist.linear.x):
            self.receive(key+'_speed', float(msg.twist.twist.linear.x), stamp(msg))

    def on_truth(self, msg):
        # Evaluation-only: no control path reads this key.
        self.receive('evaluation_speed', float(msg.twist.twist.linear.x), stamp(msg))

    def on_lap(self, msg):
        try:
            data = json.loads(msg.data)
            value = (int(data['collision_count']), int(data['epoch']))
            self.receive('lap', value, float(data['stamp_s']))
        except (ValueError, KeyError, TypeError):
            self.policy.abort('invalid reset/collision telemetry')

    def on_gate(self, msg):
        try:
            data = json.loads(msg.data)
            self.receive('gate', bool(data['enabled'] and data['owner'] == '/acceleration_calibration'))
        except (ValueError, KeyError, TypeError):
            self.receive('gate', False)

    def input_problem(self, now, physics):
        if not math.isfinite(physics) or physics <= 0:
            return 'waiting for simulator clock from bridge'
        for key in ('motion_speed', 'clearance', 'yaw_rate', 'steering', 'throttle', 'lap', 'gate'):
            if now-self.receipts.get(key, -math.inf) > .3:
                return 'missing or stale '+key+' telemetry'
            value = self.latest[key]
            if isinstance(value, float) and not math.isfinite(value):
                return 'invalid '+key+' telemetry'
        for key in ('motion_speed', 'clearance', 'yaw_rate', 'lap'):
            sensor = self.stamps.get(key)
            if sensor is None or not -1e-6 <= physics-sensor <= .25:
                return key+' timestamp is not aligned with simulator clock'
        if not self.latest.get('gate', False):
            return 'waiting for exclusive calibration command ownership'
        return None

    def inputs_healthy(self, now, physics):
        return CalibrationSession.input_problem(self, now, physics) is None

    def publish(self, throttle):
        self.throttle_pub.publish(Float32(data=float(throttle)))
        self.steering_pub.publish(Float32(data=0.))

    def tick(self):
        now = time.monotonic()
        if self.last_tick_wall is not None and now-self.last_tick_wall < .045:
            return
        self.last_tick_wall = now
        physics = self.get_clock().now().nanoseconds/1e9
        if now-self.started > 120. and self.policy.phase == 'waiting':
            self.policy.abort('no suitable stationary straight within 120 seconds')
        clearance = self.latest.get('clearance', (0., 0.))
        counters = self.latest.get('lap', (0, 0))
        speed = 0.
        for source in ('wheel_speed', 'lidar_speed', 'motion_speed'):
            if (now-self.receipts.get(source, -math.inf) <= .25
                    and self.stamps.get(source) is not None
                    and -1e-6 <= physics-self.stamps[source] <= .25):
                speed = max(speed, self.latest[source])
        problem = self.input_problem(now, physics)
        throttle = self.policy.step(physics, speed,
            *clearance, self.latest.get('yaw_rate', 0.), self.latest.get('steering', 0.),
            *counters, healthy=problem is None)
        if problem and self.policy.phase == 'waiting':
            self.policy.reason = problem
        elif (problem and self.policy.phase == 'aborted'
                and self.policy.reason == 'sensor or command-ownership telemetry unavailable'):
            self.policy.reason = problem+'; throttle released'
        self.publish(throttle)
        row = safe_json(dict(simulation_stamp_s=physics, phase=self.policy.phase,
            reason=self.policy.reason, command_throttle=throttle,
            applied_throttle=self.latest.get('throttle'), applied_steering=self.latest.get('steering'),
            yaw_rate_rad_s=self.latest.get('yaw_rate'), forward_clearance_m=clearance[0],
            side_clearance_m=clearance[1], estimated_travel_m=self.policy.distance,
            **{key+'_speed_m_s': self.latest.get(key+'_speed') for key in ('wheel', 'lidar', 'motion', 'evaluation')},
            **{key+'_stamp_s': self.stamps.get(key+'_speed') for key in ('wheel', 'lidar', 'motion', 'evaluation')}))
        self.samples.append(row)
        if self.csv is None:
            self.csv = csv.DictWriter(self.csv_file, fieldnames=list(row))
            self.csv.writeheader()
        self.csv.writerow(row)
        self.csv_file.flush()
        if self.policy.phase != self.last_phase or self.last_print is None or now-self.last_print > 1.:
            print(f'Calibration: {self.policy.phase} | {self.policy.reason} | '
                  f'speed {self.latest.get("wheel_speed", 0.):.2f} m/s | clear {clearance[0]:.1f} m', flush=True)
            self.last_phase, self.last_print = self.policy.phase, now

    def run(self):
        existing = set(self.get_node_names()) & {'autodrive_bridge', 'local_odometry_node',
            'race_driver', 'nmpc_tracker', 'mapping_controller', 'map_localization', 'teleop_keyboard'}
        if existing:
            raise RuntimeError('Stop the existing stack first: '+str(sorted(existing)))
        self.start('bridge', 'autodrive_roboracer', 'autodrive_bridge', 'autodrive_bridge',
            parameters=dict(command_owner='/acceleration_calibration', publish_camera_images=False,
                            use_simulator_clock=True, publish_world_tf=False, publish_wheel_tf=False))
        self.start('frontend', 'autodrive_roboracer', 'local_odometry_node', 'local_odometry_node',
            parameters=dict(use_sim_time=True, meters_per_encoder_unit=.059,
                use_imu_speed_observer=True,
                refine_encoder_scale=False, max_speed=12., output_dir=str(self.root/'odometry')))
        print('Position at the beginning of a long straight, select Autonomous, then Connect. '
              'One automatic acceleration/coast trial; Stop releases throttle.', flush=True)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=.02)
            for key, (process, _) in self.children.items():
                if process.poll() is not None:
                    self.policy.abort(key+' exited')
            self.tick()
            if self.policy.phase in self.policy.terminal:
                self.terminal_since = self.terminal_since or time.monotonic()
                if time.monotonic()-self.terminal_since >= .5:
                    break

    def close(self):
        self.publish(0.)
        errors = []
        for key in reversed(list(self.children)):
            try:
                self.stop_child(key)
            except Exception as exc:
                errors.append(key+': '+str(exc))
        report = trial_summary(self.samples, self.policy)
        report['cleanup_errors'] = errors
        self.record('session_end', None, phase=self.policy.phase, reason=self.policy.reason)
        (self.root/'report.json').write_text(json.dumps(safe_json(report), indent=2)+'\n')
        self.log.close()
        self.csv_file.close()
        print('Calibration files saved: '+str(self.root), flush=True)
        if errors:
            raise RuntimeError('Calibration cleanup failed: '+'; '.join(errors))


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CalibrationSession()
    def interrupt(signum, frame):
        node.policy.abort('stopped by user; throttle released')
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        node.run()
    except BaseException as exc:
        node.policy.abort(str(exc) or type(exc).__name__)
        raise
    finally:
        try:
            node.close()
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
