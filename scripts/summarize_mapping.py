"""Evaluate an observer recording and fit preliminary longitudinal response.

Usage: python3 scripts/summarize_mapping.py PATH/TO/evaluation.jsonl
Ground truth is used only in the error report, never in the fitted vehicle response.
"""

import json
import math
from pathlib import Path
import sys

import numpy as np


def summarize(path):
    records = [json.loads(line) for line in Path(path).read_text().splitlines()]
    rows = [r for r in records if all(k in r for k in
            ('evaluation_ground_truth', 'odometry', 'map_pose', 'control'))]
    if len(rows) < 20:
        raise ValueError('insufficient synchronized evaluation records')
    t = np.array([r['elapsed_s'] for r in rows])
    truth = np.array([r['evaluation_ground_truth']['pose'] for r in rows])
    estimates = {key: np.array([r['odometry']['pose'] if key == 'odometry' else r[key]
                               for r in rows]) for key in ('odometry', 'map_pose')}
    output = {'duration_s': float(t[-1] - t[0]), 'samples': len(rows),
              'max_estimated_speed_m_s': max(abs(r['odometry']['speed']) for r in rows),
              'collision_change': rows[-1]['collisions'] - rows[0]['collisions'],
              'lap_change': rows[-1].get('laps', 0) - rows[0].get('laps', 0)}
    armed = [r for r in rows if r['control']['enabled']]
    steady = [r for r in armed if r['control']['healthy'] and r['elapsed_s'] > 5
              and abs(r['control']['steering']) < .15 and r['control']['reference_m_s'] > 1.0]
    output['controller'] = {
        'armed_samples': len(armed),
        'healthy_fraction': sum(r['control']['healthy'] for r in armed) / max(1, len(armed)),
        'straight_tracking_samples': len(steady),
        'straight_mean_absolute_error_m_s': (float(np.mean([
            abs(r['control']['speed_m_s'] - r['control']['reference_m_s']) for r in steady]))
            if steady else None)}
    was_armed = False
    stop = None
    for r in rows:
        if r['control']['enabled']:
            was_armed = True
        elif was_armed:
            stop = r
            break
    if stop is not None:
        stopped = next((r for r in rows if r['elapsed_s'] >= stop['elapsed_s']
                        and abs(r['control']['speed_m_s']) < .05), None)
        output['coasting_stop'] = {
            'initial_speed_m_s': stop['control']['speed_m_s'],
            'time_to_below_0_05_m_s': (stopped['elapsed_s'] - stop['elapsed_s']
                                       if stopped else None),
            'odometry_distance_m': (float(np.linalg.norm(
                np.array(stopped['odometry']['pose'][:2]) - stop['odometry']['pose'][:2]))
                if stopped else None)}
    for key, poses in estimates.items():
        angle = poses[0, 2] - truth[0, 2]
        rotate = np.array([[math.cos(angle), -math.sin(angle)],
                           [math.sin(angle), math.cos(angle)]])
        aligned = (truth[:, :2] - truth[0, :2]) @ rotate.T + poses[0, :2]
        errors = np.linalg.norm(poses[:, :2] - aligned, axis=1)
        yaw = poses[:, 2] - truth[:, 2] - angle
        output[key] = {'position_rmse_m': float(np.sqrt(np.mean(errors ** 2))),
                       'final_position_error_m': float(errors[-1]),
                       'final_yaw_error_rad': float(math.atan2(math.sin(yaw[-1]),
                                                               math.cos(yaw[-1])))}
    # Downsample by actual filtered-odometry stamps, then by >=0.15 s for derivatives.
    selected, last = [], -math.inf
    for r in rows:
        stamp = r['odometry']['stamp_s']
        if stamp - last >= .15:
            selected.append(r)
            last = stamp
    matrix, target = [], []
    for left, right in zip(selected, selected[1:]):
        dt = right['odometry']['stamp_s'] - left['odometry']['stamp_s']
        v, next_v = left['odometry']['speed'], right['odometry']['speed']
        control = left['control']
        if (.1 < dt < .4 and v > .1 and abs(control['steering']) < .15
                and left.get('health', {}).get('tracking_valid')):
            matrix.append([control['throttle'], -v, -1.])
            target.append((next_v - v) / dt)
    if len(matrix) >= 30:
        x, y = np.asarray(matrix), np.asarray(target)
        split = int(.7 * len(x))
        fit, _, rank, _ = np.linalg.lstsq(x[:split], y[:split], rcond=None)
        error = x[split:] @ fit - y[split:]
        rmse = float(np.sqrt(np.mean(error ** 2)))
        baseline = float(np.sqrt(np.mean(y[split:] ** 2)))
        output['preliminary_response_fit'] = {
            'model': 'dv/dt = A*throttle - B*v - C; sensor estimates only',
            'A_B_C': fit.tolist(), 'rank': int(rank), 'samples': len(x),
            'held_out_rmse_m_s2': rmse,
            'zero_acceleration_baseline_rmse_m_s2': baseline,
            'usable': bool(rank == 3 and np.all(fit >= 0) and rmse < .3
                           and rmse < .8 * baseline and np.std(x[:split, 0]) > .005),
            'applied_to_controller': False,
            'warning': 'Preliminary; scan noise and actuator delay can bias derivatives.'}
    else:
        output['preliminary_response_fit'] = {'usable': False, 'samples': len(matrix),
                                              'reason': 'insufficient straight motion'}
    return output


if __name__ == '__main__':
    result = summarize(sys.argv[1])
    destination = Path(sys.argv[1]).with_name('summary.json')
    destination.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
