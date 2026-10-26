"""Plot independently recorded map-frame tracking and solver evidence; never drive."""

from autodrive_roboracer.racing_reference import RacingReference, SpeedLimits
from autodrive_roboracer.track_geometry import TrackMap, PlanningConfig, load_validated_path
import numpy as np
from matplotlib.transforms import Affine2D
import matplotlib.pyplot as plt
import argparse
import json
import yaml
from pathlib import Path

import matplotlib
matplotlib.use('Agg')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_file')
    parser.add_argument('path_file')
    parser.add_argument('evaluation', help='validate_mapping output directory')
    parser.add_argument('--pace', type=float)
    parser.add_argument('--controller-config', help='Use the recorded profile limits, not defaults')
    args = parser.parse_args()
    root = Path(args.evaluation)
    grid = TrackMap.load(args.map_file)
    path = load_validated_path(args.path_file, grid, PlanningConfig())
    parameters = (yaml.safe_load(Path(args.controller_config).read_text())[
        'nmpc_tracker']['ros__parameters'] if args.controller_config else {})
    args.pace = float(parameters.get('pace', .6)) if args.pace is None else args.pace
    defaults = SpeedLimits()
    limits = {name: parameters.get(name, getattr(defaults, name))
              for name in ('friction', 'grip_fraction', 'lateral_acceleration', 'acceleration')}
    limits['deceleration'] = parameters.get('coast_deceleration', defaults.deceleration)
    route = RacingReference(path, SpeedLimits(maximum=args.pace, **limits))
    rows = [json.loads(s) for s in (root/'evaluation.jsonl').read_text().splitlines()]
    rows = [d for d in rows if 'map_pose' in d and 'control' in d]
    if not rows:
        raise ValueError('no map-frame tracking observations')
    poses = np.array([d['control'].get('estimated_map_pose')
                      or d['control'].get('observed_map_pose') or d['map_pose'] for d in rows])
    elapsed = np.array([d['elapsed_s'] for d in rows])
    error = np.array([route.project(p[:2], p[2])[1] for p in poses])
    enabled = np.array([d['control']['enabled'] for d in rows])
    speed = np.array([d.get('odometry', {}).get('speed', 0) for d in rows])
    reference = np.array([d['control']['reference_m_s'] for d in rows])
    truth = None
    truth_error = None
    if all('evaluation_ground_truth' in d for d in rows):
        raw = np.array([d['evaluation_ground_truth']['pose'] for d in rows])
        angle = poses[0, 2]-raw[0, 2]
        rotation = np.array([[np.cos(angle), -np.sin(angle)],
                             [np.sin(angle), np.cos(angle)]])
        truth = np.column_stack(((raw[:, :2]-raw[0, :2])@rotation.T+poses[0, :2],
                                 raw[:, 2]+angle))
        truth_error = np.array([route.project(p[:2], p[2])[1] for p in truth])
    fig, (ax, chart) = plt.subplots(2, 1, figsize=(13, 9),
                                    gridspec_kw={'height_ratios': [1.6, 1]})
    transform = Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])+ax.transData
    ax.imshow(grid.free, origin='lower', cmap='gray', vmin=0, vmax=1, alpha=.85,
              extent=[0, grid.free.shape[1]*grid.resolution,
                      0, grid.free.shape[0]*grid.resolution], transform=transform)
    line = route.at(route.s)[0]
    ax.plot(*line.T, color='darkorange', linewidth=2, label='Validated geometric line')
    ax.plot(*poses[:, :2].T, color='mediumseagreen', linewidth=1.2, linestyle='--',
            label='Sensor-only localization')
    if truth is not None:
        ax.plot(*truth[:, :2].T, color='deepskyblue', linewidth=1.7,
                label='Actual travel (simulator ground truth; initial pose aligned once)')
    ax.scatter(*poses[0, :2], color='limegreen', label='Test start', zorder=4)
    ax.set_aspect('equal')
    ax.set_xlim(line[:, 0].min()-1, line[:, 0].max()+1)
    ax.set_ylim(line[:, 1].min()-1, line[:, 1].max()+1)
    ax.set(xlabel='Map x (m)', ylabel='Map y (m)', title='NMPC tracking evidence')
    ax.legend(loc='upper center', ncol=2, fontsize=8)
    chart.plot(elapsed, speed, label='Measured speed (m/s)', color='teal')
    chart.plot(elapsed, reference, label='MPC speed command (m/s)', color='orange', alpha=.8)
    chart.plot(elapsed, error, label='Distance to line (m)', color='purple')
    if truth_error is not None:
        chart.plot(elapsed, truth_error, label='Actual travel distance to line (m)',
                   color='deepskyblue', alpha=.8)
    chart.set(xlabel='Time (s)', title='Speed and geometric tracking error')
    chart.grid(alpha=.2)
    chart.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(root/'tracking.png', dpi=160)
    plt.close(fig)
    for name, zoom in [('actual_vs_planned.png', False), ('right_turn_tracking.png', True)]:
        fig, ax = plt.subplots(figsize=(7, 7) if zoom else (14, 5.5))
        transform = Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])+ax.transData
        ax.imshow(grid.free, origin='lower', cmap='gray', vmin=0, vmax=1, alpha=.85,
                  extent=[0, grid.free.shape[1]*grid.resolution,
                          0, grid.free.shape[0]*grid.resolution], transform=transform)
        ax.plot(*line.T, color='darkorange', linewidth=2.2, label='Calculated route')
        ax.plot(*poses[:, :2].T, color='mediumseagreen', linewidth=1.2, linestyle='--',
                label='Sensor localization')
        if truth is not None:
            ax.plot(*truth[:, :2].T, color='deepskyblue', linewidth=2,
                    label='Actual travel (ground truth)')
        actual = poses if truth is None else truth
        ax.scatter(*actual[0, :2], color='limegreen', s=35, zorder=4, label='Start')
        ax.scatter(*actual[-1, :2], color='crimson', s=45, marker='x', zorder=4, label='Stop')
        ax.set_xlim((7, 11.6) if zoom else (line[:, 0].min()-1, line[:, 0].max()+1))
        ax.set_ylim((-4.4, .5) if zoom else (line[:, 1].min()-1, line[:, 1].max()+1))
        ax.set_aspect('equal')
        ax.set(xlabel='Map x (m)', ylabel='Map y (m)',
               title='Recorded travel vs calculated route')
        ax.legend(loc='upper center', ncol=2, fontsize=8)
        fig.tight_layout()
        fig.savefig(root/name, dpi=160)
        plt.close(fig)
    fig, ax = plt.subplots(figsize=(12, 3))
    ax.plot(route.s, route.velocity, color='teal')
    ax.set(xlabel='Distance around loop (m)', ylabel='Planned speed (m/s)',
           title=f'Periodic feasible speed profile; pace ceiling {args.pace:g} m/s')
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(root/'speed_profile.png', dpi=160)
    plt.close(fig)
    moving = enabled & (speed > .15)
    metrics = {'samples': len(rows), 'duration_s': float(elapsed[-1]),
               'moving_samples': int(moving.sum()),
               'moving_error_rmse_m': (float(np.sqrt(np.mean(error[moving]**2)))
                                       if moving.any() else None),
               'moving_error_p95_m': float(np.percentile(error[moving], 95))
               if moving.any() else None,
               'peak_speed_m_s': float(speed.max()),
               'collision_change': rows[-1].get('collisions', 0)-rows[0].get('collisions', 0),
               'lap_change': rows[-1].get('laps', 0)-rows[0].get('laps', 0),
               'final_control_reason': rows[-1]['control']['reason'],
               'evaluation_frame': 'sensor-only map localization; not independent ground truth'}
    metrics['speed_profile_limits'] = vars(route.limits)
    if truth_error is not None:
        metrics.update(actual_travel_error_rmse_m=float(np.sqrt(np.mean(truth_error[moving]**2)))
                       if moving.any() else None,
                       actual_travel_error_p95_m=float(np.percentile(truth_error[moving], 95))
                       if moving.any() else None,
                       ground_truth_alignment=(
                           'one initial-pose SE2 alignment, never fitted to path'))
    (root/'tracking_report.json').write_text(json.dumps(metrics, indent=2)+'\n')
    print(json.dumps(metrics), flush=True)


if __name__ == '__main__':
    main()
