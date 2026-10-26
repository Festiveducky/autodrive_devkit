"""Replay recorded adjacent scans with alternative forward-speed ICP seeds; never drive."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from autodrive_roboracer.local_odometry import PointToLineMatcher, scan_points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    parser.add_argument('--start', type=float, required=True, help='ROS acquisition seconds')
    parser.add_argument('--end', type=float, required=True)
    parser.add_argument('--speed', type=float, default=2.8, help='alternative seed, not truth')
    args = parser.parse_args()
    if not args.end > args.start or not np.isfinite([args.start, args.end, args.speed]).all():
        parser.error('finite times/speed and end > start required')
    previous, results = None, []
    matcher = PointToLineMatcher()
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as database:
        topic = database.execute('select id from topics where name=?',
                                 ('/autodrive/roboracer_1/lidar',)).fetchone()[0]
        for data, in database.execute('select data from messages where topic_id=? '
                                      'order by timestamp', (topic,)):
            scan = deserialize_message(data, LaserScan)
            stamp = scan.header.stamp.sec+scan.header.stamp.nanosec/1e9
            if stamp > args.end:
                break
            points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                                 scan.range_min, scan.range_max)
            if previous is not None and stamp >= args.start:
                dt = stamp-previous[0]
                for speed in (0., args.speed):
                    result = matcher.match(previous[1], points, np.array([speed*dt, 0., 0.]))
                    results.append(dict(stamp_s=stamp, dt_s=dt, seed_speed_m_s=speed,
                                        valid=result.valid, reason=result.reason,
                                        motion=result.motion.tolist(),
                                        residual_m=result.residual_m))
            previous = stamp, points
    Path(args.output).write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
