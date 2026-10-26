"""Bounded stationary map reacquisition near the last known pose; never arms/publishes TF."""

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistWithCovarianceStamped
from std_msgs.msg import String

from autodrive_roboracer.local_odometry import compose, inverse, scan_points
from autodrive_roboracer.map_matching import StaticMapMatcher
from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, footprint_world, footprint_offsets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_file')
    parser.add_argument('last_recording')
    parser.add_argument('output')
    args = parser.parse_args()
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=True)
    rows = [json.loads(s) for s in
            (Path(args.last_recording)/'evaluation.jsonl').read_text().splitlines()]
    prior = next(d['control']['estimated_map_pose'] for d in reversed(rows)
                 if d.get('control', {}).get('estimated_map_pose') is not None)
    state = {'scans': []}
    rclpy.init()
    node = rclpy.create_node('stationary_reacquisition_probe')
    kept = [node.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                     lambda m: state['scans'].append(m), qos_profile_sensor_data),
            node.create_subscription(TwistWithCovarianceStamped, '/local_odometry/wheel_twist',
                                     lambda m: state.update(speed=m.twist.twist.linear.x),
                                     qos_profile_sensor_data),
            node.create_subscription(String, '/nmpc/status',
                                     lambda m: state.update(control=json.loads(m.data)), 1)]
    try:
        end = time.monotonic()+8
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if len(state['scans']) >= 3 and 'speed' in state and 'control' in state:
                break
        if (len(state['scans']) < 3 or abs(state.get('speed', 100.)) > .1
                or state.get('control', {}).get('enabled', True)):
            raise ValueError('stationary disabled state and fresh scans required')
        scans = state['scans'][-3:]
    finally:
        node.destroy_node()
        rclpy.shutdown()
    grid, vehicle = TrackMap.load(args.map_file), PlanningConfig()
    matcher, mount = StaticMapMatcher(grid), np.array([.2733, 0., 0.])
    points = [scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
              for s in scans]
    np.savez(root/'scan_snapshot.npz', points=points[-1], prior=prior)
    candidates = []
    for dx in np.arange(-1.2, 1.201, .4):
        for dy in np.arange(-1.2, 1.201, .4):
            for angle in np.arange(-.6, .601, .2):
                seed = compose(np.asarray(prior)+[dx, dy, angle], mount)
                result = matcher.match(points[-1], seed)
                if not result.valid or result.residual_m > .025 or result.overlap < .8:
                    continue
                base = compose(result.motion, inverse(mount))
                body = footprint_world(base[None, :2], base[2:3],
                                       footprint_offsets(vehicle, dense=True))
                clearance = float(grid.clearance(body).min())
                if clearance <= .02:
                    continue
                candidates.append(dict(pose=base.tolist(), residual_m=result.residual_m,
                                       overlap=result.overlap, body_clearance_m=clearance))
    candidates.sort(key=lambda d: d['residual_m'])
    clusters = []
    for candidate in candidates:
        p = np.array(candidate['pose'])
        if all(np.linalg.norm(p[:2]-np.array(c['pose'][:2])) > .2
               or abs(math.atan2(math.sin(p[2]-c['pose'][2]),
                                 math.cos(p[2]-c['pose'][2]))) > .12 for c in clusters):
            clusters.append(candidate)
    valid = bool(clusters and (len(clusters) == 1
                              or clusters[1]['residual_m'] > clusters[0]['residual_m']+.005))
    confirmation = []
    if valid:
        base = np.asarray(clusters[0]['pose'])
        for scan_points_held_out in points[:-1]:
            result = matcher.match(scan_points_held_out, compose(base, mount))
            pose = compose(result.motion, inverse(mount))
            angle_error = math.atan2(math.sin(pose[2]-base[2]), math.cos(pose[2]-base[2]))
            good = bool(result.valid and result.residual_m <= .025 and result.overlap >= .8
                        and np.linalg.norm(pose[:2]-base[:2]) < .05 and abs(angle_error) < .03)
            confirmation.append(good)
        valid = valid and all(confirmation)
    report = dict(accepted=valid, candidates=len(candidates), clusters=clusters[:8],
                  other_scan_checks=confirmation,
                  prior=prior, method='bounded multistart wall-map fit; sensor only')
    (root/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    assert kept


if __name__ == '__main__':
    main()
