"""Replay a calibration JSONL without ROS, driving, or truth entering the observer."""
import argparse
import json
from pathlib import Path

import numpy as np

from autodrive_roboracer.longitudinal_velocity import LongitudinalVelocity
from autodrive_roboracer.local_odometry import WheelTracker


def replay(directory, output):
    rows = [json.loads(line) for line in (directory/'telemetry.jsonl').read_text().splitlines()]
    truth = sorted((r['sensor_stamp_s'], r['value']) for r in rows
                   if r['stream'] == 'evaluation_speed')
    observer = LongitudinalVelocity()
    wheels = WheelTracker()
    predicted, measured = [], []
    latest_wheel = None
    for row in rows:
        t, stream = row.get('sensor_stamp_s'), row['stream']
        if t is None:
            continue
        if stream in ('left_encoder', 'right_encoder'):
            pair = wheels.observe(stream.split('_')[0], t, row['positions'][0])
            if pair is not None:
                t = pair[0]
                current, earlier = wheels.position(t), wheels.position(t-.1)
                if current is not None and earlier is not None:
                    latest_wheel = (current-earlier)*.059/.1
                    observer.wheel(t, latest_wheel)
        elif stream == 'lidar_speed':
            observer.scan(t, row['value'])
        elif stream == 'imu':
            observer.imu(t, row['linear_acceleration'][0], row['angular_velocity'][2])
            estimate = observer.estimate(t)
            if estimate is not None:
                predicted.append([t, estimate['speed'], latest_wheel, estimate['anchor_age_s']])
    if not predicted or not truth:
        raise ValueError('no usable observer/evaluation samples')
    values = np.asarray(predicted, dtype=float)
    evaluation = np.interp(values[:, 0], *np.asarray(truth).T)
    moving = evaluation > .5
    error = values[:, 1]-evaluation
    wheel_error = values[:, 2]-evaluation
    raw = np.asarray(truth)
    report = dict(recording=str(directory), evaluation_only=True,
        observer_uses_ground_truth=False, samples=len(values),
        moving_speed_rms_m_s=float(np.sqrt(np.mean(error[moving]**2))),
        moving_wheel_speed_rms_m_s=float(np.sqrt(np.mean(wheel_error[moving]**2))),
        moving_peak_absolute_error_m_s=float(max(abs(error[moving]))),
        false_stationary_samples=int(np.sum((evaluation > .5) & (values[:, 1] < .1))),
        raw_wheel_false_stationary_samples=int(np.sum((evaluation > .5) & (values[:, 2] < .1))),
        rejected_wheel_updates=observer.rejected_wheels, rejected_scan_updates=observer.rejected_scans,
        final_estimate_m_s=float(values[-1, 1]), imu_bias_m_s2=observer.bias)
    output.mkdir(parents=True, exist_ok=False)
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    np.savetxt(output/'velocity.csv', np.c_[values[:, :3], evaluation], delimiter=',',
        header='stamp_s,observer_m_s,wheel_m_s,evaluation_m_s', comments='')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(raw[:, 0], raw[:, 1], label='Simulator evaluation only', color='black')
    ax.plot(values[:, 0], values[:, 2], label='Wheel estimate', alpha=.65)
    ax.plot(values[:, 0], values[:, 1], label='Wheel/scan + bounded IMU estimate')
    ax.set(xlabel='Simulation time (s)', ylabel='Speed (m/s)',
           title='Recorded calibration replay; no simulator driving')
    ax.legend()
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(output/'velocity.png', dpi=150)
    plt.close(fig)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    print(json.dumps(replay(args.recording, args.output), indent=2))
