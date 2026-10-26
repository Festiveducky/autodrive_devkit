"""Compare geometric trackers on the saved line with a delayed steering plant; no ROS."""

import argparse
from collections import deque
import json
import math
from pathlib import Path

import numpy as np

from autodrive_roboracer.geometric_tracker import GeometricTracker
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, load_validated_path


def run(route, speed, feedforward, delay=.15, preview=0., lookahead=.35,
        yaw_feedback=0., turn_gain=1.):
    config = MPCConfig(model_mode='kinematic', steering_rate=1.)
    tracker = GeometricTracker(route, config, curvature_feedforward=feedforward,
                               feedforward_preview=preview, speed_lookahead=lookahead,
                               yaw_feedback_gain=yaw_feedback)
    rear, yaw, curvature, _ = route.at(0.)
    rear = rear.copy()
    delta = math.atan(.33*curvature)
    command = np.array([speed, delta])
    queue = deque([delta]*max(1, round(delay/.01)))
    errors, outward, timings = [], [], []
    progress = None
    for step in range(math.ceil(2*route.length/(speed*.01))):
        if step % 5 == 0:
            progress, error, _ = route.project(rear, yaw, progress)
            point, heading, curvature, _ = route.at(progress)
            lateral = float((rear-point)@np.array([-math.sin(heading), math.cos(heading)]))
            state = np.r_[rear+.165*np.array([math.cos(yaw), math.sin(yaw)]),
                          yaw, speed, 0., turn_gain*speed*math.tan(delta)/.33, delta]
            tracker.submit(state, command, np.array([[*point, heading, speed, curvature]]), 1,
                           measured_yaw_rate=state[5])
            result = tracker.poll()
            command = np.asarray(result['command'])
            timings.append(result['solve_s'])
            errors.append(error)
            if progress % route.length < .6*route.length and abs(curvature) > .1:
                outward.append(-lateral*np.sign(curvature))
        queue.append(command[1])
        applied = queue.popleft()
        delta += (1-math.exp(-.01/.02))*(applied-delta)
        rate = turn_gain*speed*math.tan(delta)/.33
        rear += .01*speed*np.array([math.cos(yaw+.005*rate), math.sin(yaw+.005*rate)])
        yaw += .01*rate
    return dict(speed_m_s=speed, curvature_feedforward=feedforward,
                preview_s=preview, speed_lookahead_s=lookahead,
                yaw_feedback_gain=yaw_feedback, plant_turn_gain=turn_gain,
                rms_m=float(np.sqrt(np.mean(np.square(errors)))), max_m=float(max(errors)),
                first_turn_outward_max_m=float(max(outward)),
                time_p95_s=float(np.percentile(timings, 95)),
                evidence='delayed kinematic plant; not Unity validation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_file')
    parser.add_argument('path_file')
    parser.add_argument('output')
    parser.add_argument('--sweep', action='store_true')
    args = parser.parse_args()
    grid = TrackMap.load(args.map_file)
    path = load_validated_path(args.path_file, grid, PlanningConfig())
    route = RacingReference(path, SpeedLimits(maximum=6., friction=3., lateral_acceleration=20.))
    baseline_cases = [(speed, ff, 0., .35)
                      for speed in (2., 3., 4., 5., 6.) for ff in (False, True)]
    cases = ([(speed, ff, preview, lookahead) for speed in (2., 4., 6.)
              for ff, preview, lookahead in [(False, 0., .2), (False, 0., .25), (False, 0., .3),
                                             (False, 0., .35), (True, .17, .35),
                                             (True, .25, .35), (True, .35, .35)]]
             if args.sweep else baseline_cases)
    rows = []
    for speed, ff, preview, lookahead in cases:
        try:
            rows.append(run(route, speed, ff, preview=preview, lookahead=lookahead))
        except ValueError as exc:
            rows.append(dict(speed_m_s=speed, curvature_feedforward=ff, preview_s=preview,
                             speed_lookahead_s=lookahead, failed=str(exc)))
    Path(args.output).write_text(json.dumps(rows, indent=2)+'\n')
    print(json.dumps(rows, indent=2))


if __name__ == '__main__':
    main()
