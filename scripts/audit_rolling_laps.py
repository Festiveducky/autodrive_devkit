"""Read existing JSONL only: audit rolling seams and the final tracking interruption."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np


def audit(run, output):
    rows = [json.loads(line) for line in next((run/'racing').glob('nmpc_*.jsonl')).read_text().splitlines()]
    active = [row for row in rows if row.get('enabled') and row.get('progress_m') is not None]
    if not active:
        raise ValueError('no enabled controller samples')
    length = active[0]['route_length_m']
    seams = []
    for a, b in zip(active, active[1:]):
        if int(a['progress_m']/length) != int(b['progress_m']/length):
            seams.append({key: b.get(key) for key in (
                'stamp_s', 'progress_m', 'measured_motion_speed_m_s', 'reference_m_s',
                'speed_loop_reference_m_s', 'tracking_error_m')})
    end = active[-1]['stamp_s']
    tail = [row for row in active if row['stamp_s'] >= end-3.]
    interruption = next((row for row in tail if row['reason'] != 'tracking'), None)
    normal = [row for row in active if row.get('healthy')]
    evaluation = [json.loads(line) for line in (run/'evaluation.jsonl').read_text().splitlines()]
    # These are observer snapshots, not synchronized ground-truth identification.
    final_observer = [{
        'stamp_s': row['control']['stamp_s'],
        'measured_motion_speed_m_s': row['control'].get('measured_motion_speed_m_s'),
        'evaluation_speed_m_s': row.get('evaluation_ground_truth', {}).get('speed'),
        'laps': row.get('laps'),
    } for row in evaluation if row.get('control', {}).get('stamp_s', 0.) >= end-1.5]
    report = dict(source=str(run), simulation_run=False, route_length_m=length,
        rolling_seams=seams, controller_samples=len(active),
        peak_measured_speed_m_s=max(row.get('measured_motion_speed_m_s') or 0. for row in active),
        model_profile_peak_m_s=active[-1].get('unrestricted_profile_peak_m_s'),
        healthy_tracking_error_p95_m=float(np.percentile([row['tracking_error_m'] for row in normal], 95)),
        maximum_control_dt_s=max(row['control_dt_s'] for row in active),
        reason_counts=dict(Counter(row['reason'] for row in active)),
        final_window_first_interruption=interruption,
        final_tracking_error_m=active[-1]['tracking_error_m'],
        final_map_pose_receipt_age_s=active[-1]['map_pose_receipt_age_s'],
        observer_speed_comparison=final_observer,
        limitation='One recorded run; observer speeds are snapshots. No unique crash cause or tire calibration established.')
    output.mkdir(parents=True, exist_ok=False)
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    t = np.array([row['stamp_s']-end for row in tail])
    def values(key):
        return [np.nan if row.get(key) is None else row[key] for row in tail]
    for key, label in [('measured_motion_speed_m_s', 'Measured speed'),
                       ('reference_m_s', 'Tracker target'),
                       ('speed_loop_reference_m_s', 'PI target'),
                       ('profile_speed_reference_m_s', 'Profile target')]:
        axes[0].plot(t, values(key), label=label)
    axes[0].set_ylabel('Speed (m/s)')
    axes[1].plot(t, values('tracking_error_m'), label='Tracking error (m)')
    axes[1].plot(t, values('map_pose_receipt_age_s'), label='Map pose receipt age (s)')
    axes[2].plot(t, values('throttle'), label='Throttle')
    axes[2].plot(t, values('steering'), label='Steering command')
    for row in tail:
        if row['reason'] != 'tracking':
            axes[2].axvline(row['stamp_s']-end, color='red', alpha=.15)
    for ax in axes:
        ax.legend(loc='best')
        ax.grid(alpha=.25)
    axes[-1].set_xlabel('Seconds relative to final recorded controller sample')
    fig.suptitle('Existing track_3 recording: tracking interruption after two laps')
    fig.tight_layout()
    fig.savefig(output/'tracking_interruption.png', dpi=150)
    plt.close(fig)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    result = audit(args.run, args.output)
    print(json.dumps({key: result[key] for key in (
        'rolling_seams', 'peak_measured_speed_m_s', 'healthy_tracking_error_p95_m',
        'final_tracking_error_m', 'final_map_pose_receipt_age_s')}, indent=2))
