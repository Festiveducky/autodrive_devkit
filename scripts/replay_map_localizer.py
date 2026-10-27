"""Replay same-stamped raw odometry and scans; never publishes or drives."""

import argparse
import json
from pathlib import Path
import sqlite3
import time
from collections import Counter

import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.serialization import deserialize_message

from autodrive_roboracer.local_odometry import compose, inverse, scan_points
from autodrive_roboracer.map_matching import MapLocalizer, StaticMapMatcher
from autodrive_roboracer.track_geometry import TrackMap


def stamp(message):
    return message.header.stamp.sec*1000000000+message.header.stamp.nanosec


def planar(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    return np.array([p.x, p.y, 2*np.arctan2(q.z, q.w)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--stop-after', type=float, default=60.)
    args = parser.parse_args()
    events = [json.loads(s) for s in (args.run/'session.jsonl').open()]
    plan = next(e for e in events if e['phase'] == 'planning')
    statuses = next((args.run/'localization').glob('map_localization_*.jsonl'))
    start = json.loads(statuses.open().readline())['stamp_s']
    mount = np.array([.2733, 0., 0.])
    localizer = MapLocalizer(StaticMapMatcher(TrackMap.load(plan['map_prefix']+'.yaml')),
                             compose(plan['initial_pose'], mount), allow_partial=True)
    poses, scans = {}, {}
    for file in sorted(args.bag.glob('*.db3')):
        with sqlite3.connect(file) as db:
            names = dict(db.execute('select id,name from topics'))
            for topic, data in db.execute('select topic_id,data from messages order by id'):
                name = names[topic]
                if name == '/local_odometry/lidar_odometry':
                    m = deserialize_message(data, Odometry)
                    poses[stamp(m)] = planar(m)
                elif name == '/autodrive/roboracer_1/lidar':
                    m = deserialize_message(data, LaserScan)
                    if start <= stamp(m)/1e9 <= start+args.stop_after:
                        scans[stamp(m)] = m
    rows = []
    for key, scan in sorted(scans.items()):
        if key not in poses:
            continue
        raw = compose(poses[key], mount)
        predicted = (localizer.initial if localizer.previous_map is None else compose(
            localizer.previous_map, compose(inverse(localizer.previous_odom), raw)))
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        started = time.perf_counter()
        result = localizer.update(points, raw)
        duration = time.perf_counter()-started
        rows.append(dict(stamp_s=key/1e9, valid=result.valid, reason=result.reason,
                         predicted=predicted.tolist(), matched=result.motion.tolist(),
                         raw=raw.tolist(), innovation=localizer.innovation,
                         residual=result.residual_m, overlap=result.overlap,
                         normal_diversity=result.normal_diversity,
                         partial_geometry=result.partial_geometry,
                         match_s=duration,
                         confirmations=localizer.confirmations))
    output = args.output or args.run/'raw_localizer_replay.json'
    output.write_text(json.dumps(rows, indent=2)+'\n')
    print(json.dumps(dict(processed=len(rows), reasons=Counter(r['reason'] for r in rows),
                          first_rejection=next((r for r in rows if not r['valid']), None),
                          timing_s=(np.quantile([r['match_s'] for r in rows],
                                                [.5, .95, 1.]).tolist() if rows else []),
                          output=str(output)), indent=2))


if __name__ == '__main__':
    main()
