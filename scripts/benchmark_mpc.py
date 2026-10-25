"""Reproducible MPC timing and tracking test against a different kinematic plant.

This uses a saved map/path and never publishes ROS commands. It is numerical evidence,
not Unity validation. The path is loaded once; only finite-horizon controls are updated.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, load_validated_path
from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.nonlinear_mpc import MPCConfig
from autodrive_roboracer.realtime_mpc import RealtimeMPC


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_file')
    parser.add_argument('path_file')
    parser.add_argument('output')
    parser.add_argument('--steps', type=int, default=100)
    args = parser.parse_args()
    grid, vehicle, config = TrackMap.load(args.map_file), PlanningConfig(), MPCConfig()
    path = load_validated_path(args.path_file, grid, vehicle)
    reference = RacingReference(path, SpeedLimits())
    controller = RealtimeMPC(grid, vehicle, config)
    rear, yaw, speed, delta = np.zeros(2), 0., 0., 0.
    command, progress, rows = np.zeros(2), None, []
    for _ in range(args.steps):
        rate = speed*math.tan(delta)/vehicle.wheelbase
        state = np.array([*(rear+config.lr*np.array([math.cos(yaw), math.sin(yaw)])),
                          yaw, speed, config.lr*rate, rate, delta])
        progress, error, _ = reference.project(rear, yaw, progress)
        result = controller.solve(state, command, reference.horizon(
            progress, config.horizon, config.dt, yaw))
        command = np.array(result['command']) if result['valid'] else np.array([0., delta])
        # Deliberately differs from the controller's dynamic model and servo.
        speed = max(0., speed+.1*np.clip((command[0]-speed)/.5, -.4, .7))
        delta += .1*(command[1]-delta)/.15
        yaw += .1*speed*math.tan(delta)/vehicle.wheelbase
        rear += .1*speed*np.array([math.cos(yaw), math.sin(yaw)])
        rows.append({'error_m': error, 'pose': [*rear, yaw], **result})
    times = np.array([d['solve_s'] for d in rows])
    report = {'steps': args.steps, 'invalid_results': sum(not d['valid'] for d in rows),
              'time_p50_p95_max_s': np.percentile(times, [50, 95, 100]).tolist(),
              'final_error_m': rows[-1]['error_m'],
              'last_20_mean_error_m': float(np.mean([d['error_m'] for d in rows[-20:]])),
              'evidence': 'numerical cross-model bench; not Unity'}
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    (output/'benchmark.json').write_text(json.dumps(report, indent=2)+'\n')
    (output/'benchmark.jsonl').write_text(''.join(json.dumps(d)+'\n' for d in rows))
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
