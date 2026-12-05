"""Offline corridor/minimum-curvature planning with auditable plots and artifacts."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np
import yaml

from autodrive_roboracer.minimum_curvature import optimize_line
from autodrive_roboracer.planning_diagnostics import announce, checking
from autodrive_roboracer.track_geometry import (
    PlanningConfig, TrackMap, extract_corridor,
    footprint_world, validate_path,
)


def arc_samples(path, spacing=.05):
    t = np.linspace(0, path.period, max(4000, len(path.points)*20)+1)
    p = path.spline(t)
    cumulative = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    s = np.linspace(0, cumulative[-1], max(32, int(np.ceil(cumulative[-1]/spacing))),
                    endpoint=False)
    parameter = np.interp(s, cumulative, t)
    points, heading, curvature, _ = path.evaluate(parameter)
    return s, points, heading, curvature, float(cumulative[-1])


def plot_outputs(grid, corridor, path, config, root, optimized=True):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D
    from matplotlib.collections import LineCollection

    ref = corridor.reference
    _, ref_points, _, _, _ = arc_samples(ref)
    _, line, _, curvature, _ = arc_samples(path)
    extent = [0, grid.free.shape[1]*grid.resolution, 0, grid.free.shape[0]*grid.resolution]

    def background(ax):
        transform = Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])+ax.transData
        ax.imshow(grid.free, origin='lower', extent=extent, cmap='gray', vmin=0, vmax=1,
                  transform=transform, interpolation='nearest', alpha=.85)
        ax.set_aspect('equal')
        ax.set_xlabel('Map x (m)')
        ax.set_ylabel('Map y (m)')
        both = np.vstack((corridor.outer_boundary, corridor.inner_boundary))
        lo, hi = both.min(axis=0)-.3, both.max(axis=0)+.3
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])

    fig, ax = plt.subplots(figsize=(14, 5.5))
    background(ax)
    for points, label, color in ((corridor.outer_boundary, 'Outer boundary', 'tomato'),
                                 (corridor.inner_boundary, 'Inner boundary', 'deepskyblue')):
        ax.plot(*points.T, color=color, linewidth=1.3, label=label)
    ax.plot(*np.vstack((ref_points, ref_points[0])).T, color='gold', label='Periodic reference')
    for i in range(0, len(ref.points), max(1, len(ref.points)//45)):
        widths = np.array([-corridor.right_width[i], corridor.left_width[i]])
        cross = ref.points[i]+widths[:, None]*corridor.normals[i]
        ax.plot(*cross.T, color='lime', alpha=.45, linewidth=.7)
    ax.scatter(*ref.points[0], color='magenta', s=30, zorder=4, label='Seam / direction start')
    ax.annotate('', xy=ref_points[8], xytext=ref_points[0],
                arrowprops={'arrowstyle': '->', 'color': 'gold', 'lw': 2})
    ax.set_title('Feature 6: extracted closed corridor and ordered reference')
    ax.legend(fontsize=8, loc='upper center', ncol=3)
    fig.tight_layout()
    fig.savefig(root/'corridor.png', dpi=160)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(14, 5.5))
    background(ax)
    ax.plot(*np.vstack((ref_points, ref_points[0])).T, color='cyan', linestyle='--',
            linewidth=1, label='Conservative reference')
    ax.plot(*np.vstack((line, line[0])).T, color='darkorange', linewidth=2,
            label='Validated planned line' if optimized else 'Conservative reference')
    indices = np.arange(0, len(line), max(1, len(line)//26))
    s, _, heading, _, _ = arc_samples(path)
    rectangle = np.array([[-config.body_rear, -config.body_half_width],
                          [config.body_front, -config.body_half_width],
                          [config.body_front, config.body_half_width],
                          [-config.body_rear, config.body_half_width],
                          [-config.body_rear, -config.body_half_width]])
    bodies = footprint_world(line[indices], heading[indices], rectangle)
    for body in bodies:
        ax.plot(*body.T, color='darkorange', alpha=.55, linewidth=.7)
    ax.scatter(*line[0], color='magenta', s=30, zorder=4, label='Seam')
    ax.set_title('Planned route and car footprints (no speed profile yet)' if optimized
                 else 'Conservative reference footprint; see report for optimization status')
    ax.legend(fontsize=8, loc='upper center', ncol=3)
    fig.tight_layout()
    fig.savefig(root/'minimum_curvature.png', dpi=160)
    plt.close(fig)

    fig, (ax, chart) = plt.subplots(1, 2, figsize=(14, 5))
    background(ax)
    segments = np.stack((line, np.roll(line, -1, axis=0)), axis=1)
    collection = LineCollection(segments, cmap='viridis', linewidth=2)
    collection.set_array(np.abs(curvature))
    ax.add_collection(collection)
    fig.colorbar(collection, ax=ax, label='Absolute curvature (1/m)')
    t = np.linspace(0, ref.period, 2000, endpoint=False)
    chart.plot(t, ref.evaluate(t)[2], color='teal', alpha=.8, label='Reference')
    chart.plot(t, path.evaluate(t)[2], color='darkorange', label='Planned')
    chart.axhline(config.curvature_limit, color='red', linestyle=':', label='Steering limit')
    chart.axhline(-config.curvature_limit, color='red', linestyle=':')
    chart.set_xlabel('Reference loop parameter (m); shared phase comparison')
    chart.set_ylabel('Signed curvature (1/m)')
    chart.legend(fontsize=8)
    chart.grid(alpha=.2)
    chart.set_title('Curvature and wrap-around continuity')
    fig.tight_layout()
    fig.savefig(root/'curvature.png', dpi=160)
    plt.close(fig)


def generate(map_file, output, config, clockwise=True, start=(0., 0.), corridor_only=False,
             max_seconds=60., candidate_score=None):
    root = Path(output).expanduser().resolve()
    if root.exists() and any(root.iterdir()):
        raise ValueError('output directory must be new or empty; preserve previous evidence')
    root.mkdir(parents=True, exist_ok=True)
    try:
        with checking('corridor extraction'):
            grid = TrackMap.load(map_file)
            corridor = extract_corridor(grid, config, clockwise, np.array(start))
        reference_validation = validate_path(grid, corridor.reference, config,
                                             debug_label='extracted reference')
        if corridor_only:
            if not reference_validation['valid']:
                raise ValueError('reference does not pass footprint/steering validation')
            line, alpha = corridor.reference, np.zeros(len(corridor.reference.points))
            report = {'planner': 'conservative_reference', 'optimized': False,
                      'fallback_used': False, 'improvement_fraction': 0.,
                      'validation': reference_validation}
        else:
            line, alpha, report = optimize_line(grid, corridor, config, max_seconds=max_seconds,
                                                candidate_score=candidate_score)
        with checking('final geometric route check'):
            final_validation = validate_path(grid, line, config, debug_label='final geometric route')
            if not final_validation['valid']:
                raise ValueError('final geometric route failed independent validation')
            report['validation'] = final_validation
        announce('geometry_outputs', 'writing', output=str(root))
        s, points, heading, curvature, length = arc_samples(line)
        # Geometry interfaces carry no invented speed field.
        np.savez_compressed(root/'corridor.npz', schema_version=1, frame='map',
                            map_sha256=grid.source_hash, direction=corridor.topology['direction'],
                            reference_points=corridor.reference.points,
                            reference_knots=corridor.reference.knots,
                            normals=corridor.normals, left_width=corridor.left_width,
                            right_width=corridor.right_width, inner=corridor.inner_boundary,
                            outer=corridor.outer_boundary,
                            offset_lower=(-corridor.right_width+config.body_half_width
                                          + config.clearance_required),
                            offset_upper=(corridor.left_width-config.body_half_width
                                          - config.clearance_required))
        np.savez_compressed(root/'path.npz', schema_version=1, frame='map', validated=True,
                            map_sha256=grid.source_hash,
                            validation_config=json.dumps(asdict(config)),
                            control_points=line.points, spline_knots=line.knots,
                            offsets=alpha, s=s, xy=points, heading=heading, curvature=curvature)
        np.savetxt(root/'path.csv', np.column_stack((s, points, heading, curvature)), delimiter=',',
                   header='s_m,x_m,y_m,heading_rad,curvature_per_m', comments='')
        report.update(schema_version=1, frame='map', map_sha256=grid.source_hash,
                      source_map=str(Path(map_file).resolve()), configuration=asdict(config),
                      topology=corridor.topology, path_length_m=length,
                      reference_validation=reference_validation,
                      minimum_corridor_width_m=float(np.min(
                          corridor.left_width+corridor.right_width)),
                      simulator_tracking_validated=False, speed_profile_available=False)
        (root/'report.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        with checking('geometry preview plots'):
            plot_outputs(grid, corridor, line, config, root,
                         report['optimized'] or report.get('feasibility_restored', False))
        announce('geometry_outputs', 'completed', output=str(root))
        return report
    except Exception as exc:
        # Failure is visible, and no partially generated path is advertised as validated.
        for name in ('path.npz', 'path.csv', 'corridor.npz', 'report.json'):
            (root/name).unlink(missing_ok=True)
        failure = {'valid': False, 'reason': str(exc), 'configuration': asdict(config)}
        if hasattr(exc, 'diagnostics'):
            failure['diagnostics'] = exc.diagnostics
        (root/'failure.json').write_text(json.dumps(failure, indent=2)+'\n')
        raise


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', required=True, help='Saved SLAM/Nav2 map YAML')
    parser.add_argument('--output', required=True, help='New output directory')
    parser.add_argument('--config', help='PlanningConfig YAML mapping')
    parser.add_argument('--counterclockwise', action='store_true')
    parser.add_argument('--corridor-only', action='store_true', help='Independently test Feature 6')
    parsed = parser.parse_args(args)
    values = yaml.safe_load(Path(parsed.config).read_text()) if parsed.config else {}
    config = PlanningConfig(**values)
    report = generate(parsed.map, parsed.output, config, not parsed.counterclockwise,
                      corridor_only=parsed.corridor_only)
    print(json.dumps({key: report[key] for key in (
        'optimized', 'improvement_fraction', 'path_length_m', 'validation')}, indent=2))


if __name__ == '__main__':
    main()
