"""Recorded scan-to-map comparison; ground truth is scoring-only, with a fixed map anchor."""

from autodrive_roboracer.track_geometry import TrackMap
from autodrive_roboracer.map_matching import StaticMapMatcher
from autodrive_roboracer.local_odometry import compose, inverse, scan_points
from tf2_ros import Buffer, TransformException
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
import rclpy
import numpy as np
import matplotlib.pyplot as plt
import argparse
import json
from pathlib import Path
import sqlite3
import time

import matplotlib
matplotlib.use('Agg')


def planar(message):
    q, t = message.rotation, message.translation
    return np.array([t.x, t.y, 2*np.arctan2(q.z, q.w)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('map_file')
    parser.add_argument('map_origin_recording',
                        help='evaluation.jsonl from the original map origin')
    parser.add_argument('output')
    args = parser.parse_args()
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=True)
    anchor = json.loads(Path(args.map_origin_recording).read_text().splitlines()[0])
    world_to_map = compose(np.array(anchor['map_pose']),
                           inverse(np.array(anchor['evaluation_ground_truth']['pose'])))
    grid = TrackMap.load(args.map_file)
    matcher = StaticMapMatcher(grid)
    rclpy.init()
    buffer = Buffer(cache_time=Duration(seconds=1000))
    scans, truth = [], []
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        for topic in ('/tf', '/tf_static'):
            for _, data in db.execute('select timestamp,data from messages where topic_id=? '
                                      'order by timestamp', (ids[topic],)):
                for t in deserialize_message(data, TFMessage).transforms:
                    if t.child_frame_id in ('odom', 'roboracer_1', 'lidar'):
                        method = buffer.set_transform_static if topic == '/tf_static' else \
                            buffer.set_transform
                        method(t, 'recorded')
        for topic, cls in [('/autodrive/roboracer_1/lidar', LaserScan),
                           ('/autodrive/roboracer_1/odom', Odometry)]:
            for receipt, data in db.execute('select timestamp,data from messages where topic_id=? '
                                            'order by timestamp', (ids[topic],)):
                m = deserialize_message(data, cls)
                if cls == LaserScan:
                    scans.append((receipt/1e9, m))
                else:
                    p, q = m.pose.pose.position, m.pose.pose.orientation
                    truth.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9, p.x, p.y,
                                  2*np.arctan2(q.z, q.w)])
    truth = np.array(truth)
    truth[:, 3] = np.unwrap(truth[:, 3])
    mount = np.array([.2733, 0., 0.])
    previous_local = previous_map = None
    rows, timings, failed = [], [], []
    for receipt, scan in scans:
        stamp = rclpy.time.Time.from_msg(scan.header.stamp)
        try:
            local = planar(buffer.lookup_transform('odom', 'lidar', stamp).transform)
            correction = planar(buffer.lookup_transform(
                'map', 'odom', stamp+Duration(seconds=.1)).transform)
        except TransformException:
            continue
        slam = compose(correction, local)
        seed = (slam if previous_map is None else compose(previous_map,
                compose(inverse(previous_local), local)))
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        started = time.monotonic()
        result = matcher.match(points, seed)
        timings.append(time.monotonic()-started)
        estimate = result.motion if result.valid else seed
        previous_map, previous_local = estimate, local
        t = stamp.nanoseconds/1e9
        expected = compose(world_to_map, np.array([np.interp(t, truth[:, 0], truth[:, i])
                                                  for i in (1, 2, 3)]))
        row = {'stamp_s': t, 'valid': result.valid, 'reason': result.reason,
               'residual_m': result.residual_m, 'overlap': result.overlap,
               'slam': compose(slam, inverse(mount)).tolist(),
               'matched': compose(estimate, inverse(mount)).tolist(),
               'odometry': compose(local, inverse(mount)).tolist(), 'truth': expected.tolist()}
        rows.append(row)
        if not result.valid:
            failed.append(row)
    (root/'poses.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    actual = np.array([row['truth'] for row in rows])
    report = {'samples': len(rows), 'accepted': sum(row['valid'] for row in rows),
              'timing_p50_p95_max_s': np.percentile(timings, [50, 95, 100]).tolist(),
              'ground_truth_alignment': 'fixed original map-origin recording; no trajectory fit',
              'first_failures': [{k: d[k] for k in ('stamp_s', 'reason', 'residual_m', 'overlap')}
                                 for d in failed[:8]]}
    fig, axes = plt.subplots(2, 1, figsize=(12, 9))
    axes[0].plot(actual[:, 0], actual[:, 1], color='black', label='Actual travel')
    times = np.array([row['stamp_s'] for row in rows])-rows[0]['stamp_s']
    for key, color in [('odometry', 'gray'), ('slam', 'tomato'), ('matched', 'teal')]:
        pose = np.array([row[key] for row in rows])
        error = pose-actual
        error[:, 2] = np.arctan2(np.sin(error[:, 2]), np.cos(error[:, 2]))
        report[key] = {'position_rms_m': float(np.sqrt(np.mean(np.sum(error[:, :2]**2, axis=1)))),
                       'yaw_rms_rad': float(np.sqrt(np.mean(error[:, 2]**2))),
                       'position_p95_m': float(np.percentile(
                           np.linalg.norm(error[:, :2], axis=1), 95)),
                       'yaw_p95_rad': float(np.percentile(abs(error[:, 2]), 95))}
        axes[0].plot(pose[:, 0], pose[:, 1], color=color, label=key, alpha=.8)
        axes[1].plot(times, np.linalg.norm(error[:, :2], axis=1), color=color, label=key)
    axes[0].set_aspect('equal')
    axes[0].set(xlabel='Map x (m)', ylabel='Map y (m)', title='Recorded localization comparison')
    axes[1].set(xlabel='Time (s)', ylabel='Position error (m)',
                title='Ground truth is evaluation only; fixed map-origin alignment')
    for ax in axes:
        ax.legend()
        ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(root/'localization_comparison.png', dpi=150)
    plt.close(fig)
    (root/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
