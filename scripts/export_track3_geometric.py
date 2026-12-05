"""Generate the basic Track 3 curvature line and export simulator-world XY."""

from pathlib import Path
import json
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from autodrive_roboracer.track_geometry import PlanningConfig, TrackMap, PeriodicPath, validate_path
from autodrive_roboracer.track_planning import generate, arc_samples


def main():
    source = ROOT / 'saved_maps/launcher_map_20261031T163236_351250Z_e1d4db3867f74d08'
    recording = ROOT / 'diagnostics/launcher_map_20261031T163236_351250Z/evaluation.jsonl'
    output = ROOT / 'exports/track3_minimum_curvature'
    output.mkdir(parents=True, exist_ok=True)
    metadata = json.loads((source / 'map.json').read_text())
    config = PlanningConfig(max_iterations=60)
    report_file = output / 'planner/report.json'
    report = (json.loads(report_file.read_text()) if report_file.exists() else
              generate(source / 'map.yaml', output / 'planner', config,
                       clockwise=metadata['clockwise'], start=metadata['planning_start'][:2],
                       max_seconds=180., candidate_score=None))
    assert report['optimized'] and report['seed_selection'] == 'curvature'
    # Use the original recording's first simultaneous stationary map/truth pair.
    # A single fixed rigid alignment preserves the SLAM map's metric geometry.
    with recording.open() as stream:
        anchor = next(d for line in stream if 'map_pose' in (d := json.loads(line))
                      and 'evaluation_ground_truth' in d
                      and d['evaluation_ground_truth']['speed'] == 0.)
    map_pose = np.array(anchor['map_pose'])
    world_pose = np.array(anchor['evaluation_ground_truth']['pose'])
    angle = world_pose[2] - map_pose[2]
    rotation = np.array([[np.cos(angle), -np.sin(angle)],
                         [np.sin(angle), np.cos(angle)]])
    translation = world_pose[:2] - rotation @ map_pose[:2]
    saved = np.load(output / 'planner/path.npz')
    corridor = np.load(output / 'planner/corridor.npz')
    # Reserve a small interpolation allowance when converting the optimized
    # spline to a standalone list that a recipient may interpolate differently.
    retained_offset_fraction = .995
    adjusted = (corridor['reference_points'] + corridor['normals']
                * (saved['offsets'] * retained_offset_fraction)[:, None])
    path = PeriodicPath(adjusted, saved['spline_knots'])
    assert validate_path(TrackMap.load(source / 'map.yaml'), path, config)['valid']
    _, local, _, _, length = arc_samples(path, spacing=.1)
    world = local @ rotation.T + translation
    # Place the seam near the supplied spawn, without forcing the optimized line
    # through a particular car position or introducing a discontinuity.
    index = np.argmin(np.linalg.norm(world - world_pose[:2], axis=1))
    local, world = (np.roll(p, -index, axis=0) for p in (local, world))
    step = world[1] - world[0]
    assert step[1] < 0, 'driving direction at spawn must face negative world y'
    csv = output / 'track3_minimum_curvature_world.csv'
    np.savetxt(csv, world, delimiter=',', fmt='%.6f', header='x_m,y_m', comments='# ')
    # Verify the actual rounded CSV, including its wrap-around edge. Also check
    # a periodic interpolant through the delivered points against the source map.
    exported = np.loadtxt(csv, delimiter=',')
    spacing = np.linalg.norm(np.roll(exported, -1, axis=0) - exported, axis=1)
    assert np.isfinite(exported).all() and len(np.unique(exported, axis=0)) == len(exported)
    assert np.all((spacing >= .05) & (spacing <= .15))
    back = (exported - translation) @ rotation
    validation = validate_path(TrackMap.load(source / 'map.yaml'), PeriodicPath(back), config)
    assert validation['valid'], validation
    summary = dict(points=len(exported), length_m=length,
                   spacing_min_m=float(spacing.min()), spacing_max_m=float(spacing.max()),
                   first_point_world_m=exported[0].tolist(),
                   initial_heading_degrees=float(np.degrees(np.arctan2(step[1], step[0]))),
                   curvature_improvement_fraction=1-path.objective()/report['reference_objective'],
                   retained_optimized_offset_fraction=retained_offset_fraction,
                   termination=report['termination'],
                   map_to_world_rotation_rad=float(angle),
                   map_to_world_translation_m=translation.tolist(),
                   anchor_map_pose=map_pose.tolist(), anchor_world_pose=world_pose.tolist(),
                   anchor_elapsed_s=anchor['elapsed_s'],
                   source_map=str(source / 'map.yaml'), source_recording=str(recording),
                   validation=validation,
                   alignment_limitation='Rigid spawn alignment of a recorded SLAM map; residual mapping drift is not corrected.',
                   simulator_tracking_validated=False)
    (output / 'export_report.json').write_text(json.dumps(summary, indent=2) + '\n')
    (output / 'README.txt').write_text(
        'track3_minimum_curvature_world.csv\n'
        'Columns: x_m,y_m (metres in simulator world coordinates).\n'
        'The first line is a # comment; numpy.loadtxt(..., delimiter=",") reads it directly.\n'
        f'{len(exported)} evenly spaced points, approximately 0.1 m apart, in driving order.\n'
        'Closed loop: connect the last point to the first; the first point is not repeated.\n'
        'The seam is near spawn (0.8021,3.1583), heading toward negative world y.\n'
        'Basic geometric objective: integral of curvature squared, with track/vehicle constraints.\n'
        'No lap-time optimization or target-speed column. This is a local optimized solution.\n'
        'Source: recorded Track 3 SLAM occupancy map. Frame alignment uses its original\n'
        'stationary map/world pose pair. Residual SLAM mapping drift is not corrected;\n'
        'the recipient icra map/centerline was not available for independent comparison.\n'
        'CSV geometry passed dense source-map footprint, steering and loop checks.\n'
        'No new simulator driving test was performed.\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.transforms import Affine2D
    grid = TrackMap.load(source / 'map.yaml')
    fig, ax = plt.subplots(figsize=(10, 8))
    transform = (Affine2D().rotate(grid.origin[2]).translate(*grid.origin[:2])
                 .rotate(angle).translate(*translation) + ax.transData)
    ax.imshow(grid.free, origin='lower', cmap='gray', interpolation='nearest',
              extent=[0, grid.free.shape[1]*grid.resolution, 0, grid.free.shape[0]*grid.resolution],
              transform=transform, alpha=.75)
    ax.plot(*np.vstack((world, world[0])).T, color='darkorange', lw=2, label='Minimum-curvature line')
    ax.scatter(*world_pose[:2], color='deepskyblue', label='Simulator spawn', zorder=4)
    ax.annotate('', xy=world[8], xytext=world[0], arrowprops=dict(arrowstyle='->', color='red', lw=2))
    lo, hi = world.min(axis=0)-1.5, world.max(axis=0)+1.5
    ax.set(xlim=(lo[0],hi[0]), ylim=(lo[1],hi[1]), aspect='equal',
           xlabel='Simulator world x (m)', ylabel='Simulator world y (m)',
           title='Track 3 geometric raceline')
    ax.legend()
    fig.tight_layout()
    fig.savefig(output / 'track3_minimum_curvature_world.png', dpi=150)
    print(json.dumps({k:v for k,v in summary.items() if k != 'validation'}, indent=2))


if __name__ == '__main__':
    main()
