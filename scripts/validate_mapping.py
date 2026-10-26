"""Bounded simulator evaluation; ground truth is recorded only by this observer.

Run inside the sourced ROS container: python3 scripts/validate_mapping.py OUTPUT --seconds 60
The mapping stack must already be running. This script arms it, records a bag, then disarms.
"""

import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String, Float32
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException


def controller_distance(control, origin):
    """Unwrapped path travel, independent of mapping-session resets and track size."""
    progress = control.get('progress_m')
    if progress is None or not math.isfinite(progress):
        return 0., origin
    if origin is None and control.get('enabled') and control.get('reason') == 'tracking':
        origin = progress
    return (0. if origin is None else max(0., progress-origin)), origin


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output')
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--stop-after-lap', action='store_true')
    parser.add_argument('--laps', type=int, default=1,
                        help='eligible lap crossings before stopping; use >=3 for rolling times')
    parser.add_argument('--max-speed', type=float, default=2.1)
    parser.add_argument('--ready-timeout', type=float, default=15.,
                        help='bounded wait for stationary localization/discovery before arming')
    parser.add_argument('--after-lap-distance', type=float, default=2.0)
    parser.add_argument('--controller', choices=('mapping', 'nmpc'), default='mapping')
    parser.add_argument('--simulation-time', action='store_true',
                        help='follow /clock and record bag receipts in simulator seconds')
    parser.add_argument('--stop-at-phase', type=float,
                        help='planned stop in the 1 m path-phase interval starting here')
    args = parser.parse_args()
    if not 0 < args.seconds <= 600:
        parser.error('duration must be in (0,600] seconds')
    if args.laps < 1:
        parser.error('laps must be positive')
    if not 0 < args.ready_timeout <= 60:
        parser.error('ready timeout must be in (0,60] seconds')
    root = Path(args.output).expanduser()
    root.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'] if args.simulation_time else None)
    node = rclpy.create_node('mapping_evaluation_only')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    values = {}
    kept = []

    def odometry(key, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        values[key] = {'pose': [p.x, p.y, yaw],
                       'speed': msg.twist.twist.linear.x,
                       'side_speed': msg.twist.twist.linear.y,
                       'yaw_rate': msg.twist.twist.angular.z,
                       'stamp_s': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9}

    for topic, key in (('/autodrive/roboracer_1/odom', 'evaluation_ground_truth'),
                       ('/local_odometry/filtered', 'odometry')):
        kept.append(node.create_subscription(Odometry, topic,
                    lambda msg, key=key: odometry(key, msg), 1))
    control_prefix = '/mapping_controller' if args.controller == 'mapping' else '/nmpc'
    for topic, key in ((control_prefix+'/status', 'control'),
                       ('/mapping_session/status', 'mapping'),
                       ('/map_localization/status', 'global_localization'),
                       ('/local_odometry/status', 'health'),
                       ('/autodrive/roboracer_1/command_status', 'gate')):
        kept.append(node.create_subscription(String, topic,
                    lambda msg, key=key: values.update({key: json.loads(msg.data)}), 1))
    kept.append(node.create_subscription(Int32, '/autodrive/roboracer_1/collision_count',
                lambda msg: values.update(collisions=msg.data), 1))
    kept.append(node.create_subscription(Int32, '/autodrive/roboracer_1/lap_count',
                lambda msg: values.update(laps=msg.data), 1))
    for topic in ('lap_time', 'last_lap_time', 'best_lap_time'):
        kept.append(node.create_subscription(Float32, '/autodrive/roboracer_1/'+topic,
                    lambda msg, topic=topic: values.update(
                        {topic+'_s': float(msg.data) if math.isfinite(msg.data) else None}), 1))
    client = node.create_client(SetBool, control_prefix+'/enable')

    def arm(enabled):
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError('controller enable service unavailable')
        future = client.call_async(SetBool.Request(data=enabled))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or not future.result().success:
            detail = future.result().message if future.done() else 'service timeout'
            raise RuntimeError('controller enable request failed: '+detail)

    topics = ['/autodrive/roboracer_1/' + key for key in (
        'lidar', 'imu', 'left_encoder', 'right_encoder', 'odom', 'throttle', 'steering',
        'steering_state',
        'lap_count', 'collision_count', 'command_status', 'throttle_command', 'steering_command',
        'lap_time', 'last_lap_time', 'best_lap_time')]
    topics += ['/tf', '/tf_static', '/map', '/pose', '/local_odometry/filtered',
               '/local_odometry/status', '/local_odometry/lidar_odometry',
               '/local_odometry/lidar_twist', '/local_odometry/wheel_twist',
               '/local_odometry/imu', control_prefix+'/status', '/mapping_session/status']
    topics += ['/map_localization/status']
    topics += ['/clock']
    bag_log = (root / 'bag_console.log').open('w')
    clock_args = ['--use-sim-time'] if args.simulation_time else []
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(root / 'bag')]
                           + clock_args + topics,
                           stdout=bag_log, stderr=subprocess.STDOUT)
    record = (root / 'evaluation.jsonl').open('x')
    reason = 'not started'
    try:
        end = time.monotonic() + args.ready_timeout
        ready = False
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if (values.get('mapping', {}).get('tracking_valid')
                    and values.get('health', {}).get('tracking_valid')
                    and 'control' in values
                    and (args.controller != 'nmpc'
                         or (values['control'].get('odometry_messages', 0) > 0
                             and values['control'].get('input_ready', False)))
                    and 'collisions' in values and 'odometry' in values
                    and abs(values['odometry']['speed']) < .15):
                ready = True
                break
        if not ready:
            raise RuntimeError('stationary map tracking not ready')
        collisions = values.get('collisions')
        initial_lap = values.get('laps', 0)
        seen_lap = initial_lap
        start_distance = values.get('mapping', {}).get('distance_traveled_m', 0)
        if collisions is None:
            raise RuntimeError('collision telemetry unavailable')
        arm(True)
        reason = 'duration completed'
        started = time.monotonic()
        last_record = -1.0
        disarmed = False
        stop_at = args.seconds
        overspeed_since = None
        lap_distance = None
        progress_origin = None
        completed_laps = 0
        while time.monotonic() - started < stop_at + 5:
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = time.monotonic() - started
            control = values.get('control', {})
            progress, length = control.get('progress_m'), control.get('route_length_m')
            if args.controller == 'nmpc':
                distance, progress_origin = controller_distance(control, progress_origin)
                minimum_lap_distance = .5*length if length else math.inf
            else:
                distance = values.get('mapping', {}).get('distance_traveled_m', 0)-start_distance
                minimum_lap_distance = 15.
            if (args.stop_at_phase is not None and not disarmed and elapsed > 2
                    and progress is not None and length
                    and args.stop_at_phase <= progress % length < args.stop_at_phase+1.):
                stop_at = min(stop_at, elapsed)
                reason = 'planned path-phase stop'
            lap = values.get('laps', initial_lap)
            if lap > seen_lap:
                crossed = lap-seen_lap
                seen_lap = lap
                if elapsed > 1 and distance > minimum_lap_distance:
                    completed_laps += crossed
                if (args.stop_after_lap and completed_laps >= args.laps
                        and not disarmed and lap_distance is None):
                    lap_distance = distance
            if lap_distance is not None and distance-lap_distance >= args.after_lap_distance:
                stop_at = min(stop_at, elapsed)
                reason = 'lap completed plus closure overlap'
            if elapsed >= stop_at and not disarmed:
                arm(False)
                disarmed = True
            if elapsed - last_record < .05:
                continue
            last_record = elapsed
            try:
                # Hold the latest global correction between SLAM graph updates;
                # evaluate the current odometry pose rather than an old common TF time.
                transform = buffer.lookup_transform('map', 'odom', rclpy.time.Time())
                t, q = transform.transform.translation, transform.transform.rotation
                angle = 2 * math.atan2(q.z, q.w)
                local = values.get('odometry', {}).get('pose')
                if local is not None:
                    values['map_pose'] = [t.x + math.cos(angle)*local[0] - math.sin(angle)*local[1],
                                          t.y + math.sin(angle)*local[0] + math.cos(angle)*local[1],
                                          angle + local[2]]
            except TransformException:
                values.pop('map_pose', None)
            record.write(json.dumps(dict(elapsed_s=elapsed, **values)) + '\n')
            record.flush()
            if abs(values.get('odometry', {}).get('speed', 0)) > args.max_speed:
                overspeed_since = elapsed if overspeed_since is None else overspeed_since
            else:
                overspeed_since = None
            if (values.get('collisions', collisions) > collisions or
                    (overspeed_since is not None and elapsed - overspeed_since > .3)):
                reason = 'collision or speed limit; disarmed early'
                break
            fault = values.get('control', {}).get('fault')
            if fault and fault != 'disabled by request' and not disarmed and elapsed > 1:
                reason = 'controller fault: '+fault
                stop_at = min(stop_at, elapsed)
                arm(False)
                disarmed = True
            if fault == 'disabled by request' and not disarmed and elapsed > 1:
                reason = 'external stop requested'
                stop_at = min(stop_at, elapsed)
                disarmed = True
    except KeyboardInterrupt:
        reason = 'interrupted'
    except Exception as exc:
        reason = 'failed: ' + str(exc)
        raise
    finally:
        try:
            arm(False)
        finally:
            record.close()
            bag.send_signal(signal.SIGINT)
            try:
                bag.wait(timeout=10)
            except subprocess.TimeoutExpired:
                bag.terminate()
                bag.wait(timeout=5)
            bag_log.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            print(json.dumps({'result': reason, 'output': str(root)}), flush=True)
    assert listener is not None and kept


if __name__ == '__main__':
    main()
