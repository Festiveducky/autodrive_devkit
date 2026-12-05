"""Offline local lap-time optimization on an arbitrary validated closed corridor.

The unchanged velocity-envelope algorithm supplies the objective. No track-specific
corner IDs, apex coordinates or phase windows enter the optimization. A late apex
can emerge when its exit benefits the following acceleration region.
"""

import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml

from autodrive_roboracer.minimum_curvature import path_from_offsets
from autodrive_roboracer.lap_time_sqp import optimize_time_line, timed_path
from autodrive_roboracer.racing_reference import SpeedLimits
from autodrive_roboracer.track_geometry import (
    PeriodicPath, PlanningConfig, TrackCorridor, TrackMap, load_validated_path, validate_path,
)
from autodrive_roboracer.track_planning import arc_samples
from autodrive_roboracer.straight_sprint import straight_metrics
from autodrive_roboracer.minimum_time import optimize_minimum_time
from autodrive_roboracer.nonlinear_lap import optimize_nonlinear_lap
from autodrive_roboracer.planning_progress import PlanningProgress
from autodrive_roboracer.planning_diagnostics import announce, checking


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', required=True)
    parser.add_argument('--baseline-directory', required=True)
    parser.add_argument('--controller-config', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--iterations', type=int, default=60)
    parser.add_argument('--generator', choices=['original', 'straight_sprint', 'minimum_time', 'nonlinear_ocp'],
                        default='original')
    parser.add_argument('--search-seconds', type=float, default=600.)
    parser.add_argument('--progress-interval', type=float, default=10.)
    parser.add_argument('--target-lap', type=float, default=6.5,
                        help='Reporting target only; never changes physical constraints')
    parser.add_argument('--steering-rate-fraction', type=float, default=1.)
    args = parser.parse_args()
    root = Path(args.output)
    if root.exists() and any(root.iterdir()):
        raise ValueError('preserve evidence: output must be new or empty')
    root.mkdir(parents=True, exist_ok=True)
    grid = TrackMap.load(args.map)
    source = Path(args.baseline_directory)
    with np.load(source/'path.npz', allow_pickle=False) as d:
        vehicle = PlanningConfig(**json.loads(str(d['validation_config'])))
    with checking('input route validation'):
        baseline = load_validated_path(source/'path.npz', grid, vehicle)
    with np.load(source/'corridor.npz', allow_pickle=False) as d:
        corridor_data = {key: d[key].copy() for key in d.files}
        if (str(d['map_sha256']) != grid.source_hash or int(d['schema_version']) != 1
                or str(d['frame']) != 'map'):
            raise ValueError('corridor map/schema mismatch')
        corridor = TrackCorridor(PeriodicPath(d['reference_points'], d['reference_knots']),
                                 d['normals'], d['left_width'], d['right_width'],
                                 d['inner'], d['outer'], dict(direction=str(d['direction'])))
    with np.load(source/'path.npz', allow_pickle=False) as d:
        alpha = d['offsets']
    if not np.allclose(path_from_offsets(corridor, alpha).points, baseline.points):
        raise ValueError('baseline path is not expressed on this corridor')
    p = yaml.safe_load(Path(args.controller_config).read_text())['nmpc_tracker']['ros__parameters']
    if abs(p['lf']+p['lr']-vehicle.wheelbase) > 1e-6:
        raise ValueError('controller and corridor vehicle geometry disagree')
    limits = SpeedLimits(maximum=p['maximum_speed'], friction=p['friction'],
                         grip_fraction=p['grip_fraction'],
                         lateral_acceleration=p['lateral_acceleration'],
                         acceleration=p['acceleration'], deceleration=p['coast_deceleration'],
                         steering_rate=p['steering_rate'], wheelbase=vehicle.wheelbase,
                         steering_rate_fraction=p.get('planning_steering_rate_fraction', 1.),
                         maximum_turn_speed=p.get('maximum_turn_speed'),
                         strategy=args.generator)
    print(json.dumps(dict(stage='optimizing', generator=args.generator,
                          search_budget_seconds=args.search_seconds)), flush=True)
    with PlanningProgress(root, args.progress_interval, args.generator) as progress:
        if args.generator in ('minimum_time', 'nonlinear_ocp'):
            optimizer = optimize_nonlinear_lap if args.generator == 'nonlinear_ocp' else optimize_minimum_time
            line, alpha, report = optimizer(
                grid, corridor, vehicle, limits, alpha, p['steering_limit'], p['steering_rate'],
                max_iterations=args.iterations, max_seconds=args.search_seconds,
                target_lap_s=args.target_lap, progress=progress)
        else:
            line, alpha, report = optimize_time_line(
                grid, corridor, vehicle, limits, alpha, p['steering_limit'], p['steering_rate'],
                max_iterations=args.iterations, steering_rate_fraction=args.steering_rate_fraction,
                straight_sprint=args.generator == 'straight_sprint', max_seconds=args.search_seconds,
                progress=progress)
    with checking('final racing route validation'):
        final_check = validate_path(grid, line, vehicle, debug_label='final racing route')
        if not final_check['valid']:
            raise ValueError('final racing route failed independent validation')
    announce('racing_outputs', 'writing', output=str(root))
    s, points, heading, curvature, length = arc_samples(line)
    np.savez_compressed(root/'path.npz', schema_version=1, frame='map', validated=True,
                        map_sha256=grid.source_hash, validation_config=json.dumps(asdict(vehicle)),
                        control_points=line.points, spline_knots=line.knots, offsets=alpha,
                        s=s, xy=points, heading=heading, curvature=curvature)
    corridor_data['reference_knots'] = np.array(report['reference_knots'])
    np.savez_compressed(root/'corridor.npz', **corridor_data)
    _, (speed_s, speed_xy, _, speed_k, speed_v, speed_length) = timed_path(line, limits)
    _, baseline_samples = timed_path(baseline, limits)
    report['baseline_straights'] = straight_metrics(
        baseline_samples[0], baseline_samples[3], baseline_samples[4], baseline_samples[5])
    report['planned_straights'] = straight_metrics(speed_s, speed_k, speed_v, speed_length)
    np.savez_compressed(root/'speed_profile.npz', schema_version=1, frame='map',
                        map_sha256=grid.source_hash, s=speed_s, xy=speed_xy,
                        curvature=speed_k, velocity=speed_v, length=speed_length,
                        limits=json.dumps(asdict(limits)))
    np.savetxt(root/'path.csv', np.column_stack((s, points, heading, curvature)), delimiter=',',
               header='s_m,x_m,y_m,heading_rad,curvature_per_m', comments='')
    report.update(generator=args.generator, path_length_m=length, configuration=asdict(vehicle),
                  source_map=str(Path(args.map).resolve()), map_sha256=grid.source_hash,
                  source_path_sha256=hashlib.sha256((source/'path.npz').read_bytes()).hexdigest(),
                  controller_config_sha256=hashlib.sha256(
                      Path(args.controller_config).read_bytes()).hexdigest(),
                  simulation_validated=False)
    (root/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    controller = yaml.safe_load(Path(args.controller_config).read_text())
    controller['nmpc_tracker']['ros__parameters']['speed_profile_strategy'] = args.generator
    (root/'controller_config.yaml').write_text(yaml.safe_dump(controller))
    announce('racing_outputs', 'files_written', output=str(root))
    with checking('racing comparison plots'):
        plot_comparison(grid, corridor, baseline, line, limits, root)
    announce('racing_outputs', 'completed', output=str(root))
    print(json.dumps({k: report[k] for k in (
        'optimized', 'baseline_estimated_lap_s', 'estimated_lap_s', 'validation')}, indent=2))


def plot_comparison(grid, corridor, baseline, candidate, limits, root):
    """Plot all phases automatically, without annotations tied to one track."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.transforms import Affine2D

    old_time, old = timed_path(baseline, limits)
    new_time, new = timed_path(candidate, limits)
    s0, xy0, _, k0, v0, _ = old
    s1, xy1, _, k1, v1, _ = new
    fig, ax = plt.subplots(figsize=(14, 6))
    transform = Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])+ax.transData
    extent = [0, grid.free.shape[1]*grid.resolution, 0, grid.free.shape[0]*grid.resolution]
    ax.imshow(grid.free, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1,
              transform=transform, interpolation='nearest')
    ax.plot(*np.vstack((xy0, xy0[0])).T, color='darkorange', lw=2,
            label=f'Current line: model {old_time:.3f} s')
    ax.plot(*np.vstack((xy1, xy1[0])).T, color='deepskyblue', lw=1.7,
            label=f'Time candidate: model {new_time:.3f} s')
    ax.set_aspect('equal')
    ax.legend()
    boundary = np.vstack((corridor.inner_boundary, corridor.outer_boundary))
    low, high = boundary.min(axis=0)-.3, boundary.max(axis=0)+.3
    ax.set_xlim(low[0], high[0])
    ax.set_ylim(low[1], high[1])
    ax.set_xlabel('Map x (m)')
    ax.set_ylabel('Map y (m)')
    ax.set_title('Offline path comparison; unchanged vehicle limits and clearance')
    fig.tight_layout()
    fig.savefig(root/'path_comparison.png', dpi=160)
    plt.close(fig)

    fig, (map_ax, chart) = plt.subplots(1, 2, figsize=(14, 5))
    map_ax.imshow(grid.free, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1,
                  transform=Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])
                  + map_ax.transData, interpolation='nearest')
    collection = LineCollection(np.stack((xy1, np.roll(xy1, -1, axis=0)), axis=1),
                                cmap='viridis', linewidth=2)
    collection.set_array(v1)
    map_ax.add_collection(collection)
    map_ax.set_xlim(low[0], high[0])
    map_ax.set_ylim(low[1], high[1])
    map_ax.set_aspect('equal')
    fig.colorbar(collection, ax=map_ax, label='Candidate model speed (m/s)')
    chart.plot(s0/old[-1], v0, color='darkorange', label='Current')
    chart.plot(s1/new[-1], v1, color='deepskyblue', label='Candidate')
    chart.set_xlabel('Fraction of each line lap distance')
    chart.set_ylabel('Modelled speed (m/s)')
    chart.legend()
    chart.grid(alpha=.25)
    fig.suptitle('Velocity envelopes recomputed with identical limits; not simulator times')
    fig.tight_layout()
    fig.savefig(root/'candidate_speed.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
