"""Causal pose prediction audit against held-out, timestamped scan-to-map poses."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from std_msgs.msg import Float32
import yaml

from autodrive_roboracer.coherent_state import propagate_map_pose
from autodrive_roboracer.local_odometry import TimedBuffer
from autodrive_roboracer.nonlinear_mpc import MPCConfig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording')
    parser.add_argument('controller_config')
    parser.add_argument('output')
    args = parser.parse_args()
    root = Path(args.recording)
    values = yaml.safe_load(Path(args.controller_config).read_text())[
        'nmpc_tracker']['ros__parameters']
    config = MPCConfig(**{key: value for key, value in values.items()
                          if key in MPCConfig.__dataclass_fields__})
    events, poses, pose_receipts = [], [], []
    with sqlite3.connect(next((root/'bag').glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        types = {'/pose': PoseWithCovarianceStamped,
                 '/local_odometry/wheel_twist': TwistWithCovarianceStamped,
                 '/autodrive/roboracer_1/steering': Float32,
                 '/autodrive/roboracer_1/steering_command': Float32}
        for topic, cls in types.items():
            for receipt, data in db.execute('select timestamp,data from messages where topic_id=? '
                                            'order by timestamp', (ids[topic],)):
                m = deserialize_message(data, cls)
                t = receipt/1e9
                if topic == '/pose':
                    p, q = m.pose.pose.position, m.pose.pose.orientation
                    stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                    sample = np.array([stamp, p.x, p.y, 2*np.arctan2(q.z, q.w)])
                    poses.append(sample)
                    pose_receipts.append(t)
                    events.append((t, 'pose', sample))
                elif topic.endswith('wheel_twist'):
                    stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                    events.append((t, 'wheel', [stamp, m.twist.twist.linear.x]))
                elif topic.endswith('steering_command'):
                    events.append((t, 'command', [t, np.array([0., m.data*config.steering_gain])]))
                else:
                    events.append((t, 'steer', [t, m.data*config.steering_feedback_gain]))
    events.sort(key=lambda row: row[0])
    poses = np.asarray(poses)
    order = np.argsort(poses[:, 0])
    poses = poses[order]
    poses[:, 3] = np.unwrap(poses[:, 3])
    wheels, steering, commands = TimedBuffer(maxlen=100), TimedBuffer(maxlen=100), []
    observed = None
    results, skipped, index = [], 0, 0
    for line in (root/'evaluation.jsonl').read_text().splitlines():
        row = json.loads(line)
        control = row.get('control', {})
        if not control.get('enabled') or control.get('predicted_actuation_state') is None:
            continue
        now = control['stamp_s']
        while index < len(events) and events[index][0] <= now:
            _, kind, value = events[index]
            if kind == 'pose':
                observed = value
            elif kind == 'wheel':
                wheels.add(*value)
            elif kind == 'steer':
                steering.add(*value)
            else:
                commands.append(value)
                commands = commands[-100:]
            index += 1
        if observed is None or not poses[0, 0] <= now <= poses[-1, 0]:
            continue
        try:
            predicted, _, _, _ = propagate_map_pose(observed[1:], observed[0], now,
                                                    wheels, steering, commands, config)
        except ValueError:
            skipped += 1
            continue
        expected = np.array([np.interp(now, poses[:, 0], poses[:, i]) for i in (1, 2, 3)])
        state = np.array(control['predicted_actuation_state'])
        previous = np.r_[state[:2]-config.lr *
                         np.array([np.cos(state[2]), np.sin(state[2])]), state[2]]
        results.append([now, *previous, *predicted, *expected])
    data = np.asarray(results)
    report = {'samples': len(data), 'skipped_missing_history': skipped,
              'evidence': ('future scan-map poses used only for scoring; '
                           'causal inputs for prediction')}
    for name, start in [('composed_ekf', 1), ('coherent_scan_pose', 4)]:
        error = data[:, start:start+3]-data[:, 7:10]
        error[:, 2] = np.arctan2(np.sin(error[:, 2]), np.cos(error[:, 2]))
        report[name] = dict(position_rms_m=float(np.sqrt(np.mean(np.sum(error[:, :2]**2, axis=1)))),
                            position_p95_m=float(np.percentile(
                                np.linalg.norm(error[:, :2], axis=1), 95)),
                            yaw_rms_rad=float(np.sqrt(np.mean(error[:, 2]**2))),
                            yaw_p95_rad=float(np.percentile(abs(error[:, 2]), 95)))
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    np.savez(output/'predictions.npz', data=data)
    print(json.dumps(report))


if __name__ == '__main__':
    main()
