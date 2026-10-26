"""Compare old/new wall-return evidence on a recorded static-track drive; never actuate."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from autodrive_roboracer.local_odometry import scan_points
from autodrive_roboracer.obstacle_evidence import novel_returns, ObstacleConfirmation
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, load_validated_path


def planar(transform):
    q, t = transform.rotation, transform.translation
    a = 2*np.arctan2(q.z, q.w)
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]), np.array([t.x, t.y])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('map_file')
    parser.add_argument('path_file')
    parser.add_argument('output')
    args = parser.parse_args()
    grid, vehicle = TrackMap.load(args.map_file), PlanningConfig()
    route = RacingReference(load_validated_path(args.path_file, grid, vehicle), SpeedLimits())
    rclpy.init()
    buffer = Buffer(cache_time=Duration(seconds=1000))
    scans = []
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        for topic in ('/tf', '/tf_static'):
            for _, data in db.execute('select timestamp,data from messages where topic_id=? '
                                      'order by timestamp', (ids[topic],)):
                for t in deserialize_message(data, TFMessage).transforms:
                    if t.child_frame_id not in ('odom', 'roboracer_1', 'lidar'):
                        continue
                    method = buffer.set_transform_static if topic == '/tf_static' else \
                        buffer.set_transform
                    method(t, 'recorded')
        for _, data in db.execute('select timestamp,data from messages where topic_id=? '
                                  'order by timestamp', (ids['/autodrive/roboracer_1/lidar'],)):
            scans.append(deserialize_message(data, LaserScan))
    counts = {'scans': 0, 'missing_transforms': 0, 'old_preview_obstacles': 0,
              'new_preview_obstacles': 0, 'confirmed_preview_obstacles': 0,
              'old_novel_returns': 0, 'new_novel_returns': 0}
    confirmation = ObstacleConfirmation()
    progress, details = None, []
    for scan in scans:
        stamp = rclpy.time.Time.from_msg(scan.header.stamp)
        try:
            local = buffer.lookup_transform('odom', 'lidar', stamp).transform
            global_tf = buffer.lookup_transform('map', 'odom', stamp+Duration(seconds=.1)).transform
        except TransformException:
            counts['missing_transforms'] += 1
            continue
        r, t = planar(local)
        g, s = planar(global_tf)
        origin = g@t+s
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max)
        world = points@r.T@g.T+origin
        # Project the sensor center; its forward offset is immaterial to this audit's
        # conservative 9 m preview. This is a comparison, not the runtime supervisor.
        progress, _, _ = route.project(origin, np.arctan2((g@r)[1, 0], (g@r)[0, 0]), progress)
        old = world[grid.clearance(world) > .12]
        new = novel_returns(grid, world, origin)
        counts['scans'] += 1
        counts['old_novel_returns'] += len(old)
        counts['new_novel_returns'] += len(new)
        counts['old_preview_obstacles'] += int(route.has_preview_obstacle(
            old, progress, 9., vehicle)) if len(old) else 0
        detected = bool(len(new) and route.has_preview_obstacle(new, progress, 9., vehicle))
        counts['new_preview_obstacles'] += int(detected)
        relevant = route.preview_obstacle_points(new, progress, 9., vehicle)
        counts['confirmed_preview_obstacles'] += int(confirmation.observe(
            stamp.nanoseconds/1e9, relevant, origin))
        if detected:
            details.append({'stamp_s': stamp.nanoseconds/1e9, 'origin': origin.tolist(),
                            'points': new.tolist(), 'clearance': grid.clearance(new).tolist()})
    Path(args.output).write_text(json.dumps(dict(counts, details=details), indent=2)+'\n')
    print(json.dumps(counts))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
