"""Report recorded rolling lap times, collisions, solver timing and pace evidence.

Run after disabling the driver. Simulator lap timing includes standing time in the
first lap, so only consecutive observed crossings establish a rolling lap time.
"""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np


def summarize(directory, controller_directory=None, path_file=None):
    root = Path(directory)
    rows = [json.loads(s) for s in (root/'evaluation.jsonl').read_text().splitlines()]
    crossings, groups = [], {}
    previous_lap = rows[0].get('laps', 0)
    for d in rows:
        lap = d.get('laps', previous_lap)
        groups[lap] = d
        if lap > previous_lap:
            crossings.append({'lap': lap, 'elapsed_s': d['elapsed_s']})
        previous_lap = lap
    for i, event in enumerate(crossings):
        d = groups[event['lap']]
        event['simulator_lap_s'] = d.get('last_lap_time_s')
        event['rolling'] = i > 0
        event['wall_lap_s'] = (event['elapsed_s']-crossings[i-1]['elapsed_s']
                               if i else None)
    rolling = [e['simulator_lap_s'] for e in crossings
               if e['rolling'] and e['simulator_lap_s'] is not None
               and e['simulator_lap_s'] > 0]
    enabled = [d for d in rows if d.get('control', {}).get('enabled')]
    moving = [d for d in enabled if d.get('odometry', {}).get('speed', 0) > .2]
    reasons = Counter(d.get('control', {}).get('reason', 'missing') for d in enabled)
    faults = sorted({d['control']['fault'] for d in rows if d.get('control', {}).get('fault')
                     and d['control']['fault'] != 'disabled by request'})
    report = {'recording': str(root), 'duration_s': rows[-1]['elapsed_s'],
              'lap_crossings': crossings, 'best_rolling_lap_s': min(rolling) if rolling else None,
              'collision_change': rows[-1].get('collisions', 0)-rows[0].get('collisions', 0),
              'faults': faults, 'enabled_reasons': dict(reasons),
              'peak_measured_speed_m_s': max(d.get('odometry', {}).get('speed', 0) for d in rows),
              'moving_mean_speed_m_s': float(np.mean([d['odometry']['speed'] for d in moving]))
              if moving else None,
              'moving_tracking_rms_m': float(np.sqrt(np.mean([
                  d['control']['tracking_error_m']**2 for d in moving]))) if moving else None}
    if moving and all('yaw_rate' in d['odometry'] for d in moving):
        lateral = np.array([abs(d['odometry']['speed']*d['odometry']['yaw_rate'])
                            for d in moving])
        report['achieved_lateral_acceleration_p90_m_s2'] = float(np.percentile(lateral, 90))
        report['grip_limit_identified'] = False
    if path_file:
        report['path_sha256'] = hashlib.sha256(Path(path_file).read_bytes()).hexdigest()
    if controller_directory:
        logs = sorted(Path(controller_directory).glob('nmpc_*.jsonl'))
        status = [json.loads(s) for s in logs[-1].read_text().splitlines()]
        results = [d['optimizer_result'] for d in status if d.get('optimizer_result')]
        if results:
            report['solver'] = {
                'results': len(results), 'accepted': sum(d['valid'] for d in results),
                'time_p50_p95_max_s': np.percentile([d['solve_s'] for d in results],
                                                    [50, 95, 100]).tolist(),
                'rejected_by_kind': dict(Counter(d.get('failure_kind', d['status'])
                                                 for d in results if not d['valid']))}
    (root/'pace_report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory')
    parser.add_argument('--controller-directory')
    parser.add_argument('--path-file')
    args = parser.parse_args()
    report = summarize(args.directory, args.controller_directory, args.path_file)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
