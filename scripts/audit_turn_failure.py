"""Read-only comparison of commands, applied steering and independent Unity motion.

Ground truth is evaluation-only. Legacy collision counters have receipt time, so
their exact physical onset is uncertain by a packet interval. Run only when stopped.
"""

import argparse
import json
from pathlib import Path
import sqlite3

import matplotlib
import matplotlib.pyplot as plt
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scipy.ndimage import gaussian_filter1d
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

matplotlib.use('Agg')


def audit(recording):
    series, control = [], []
    with sqlite3.connect(next((recording/'bag').glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        for topic, cls in [('/autodrive/roboracer_1/steering_state', JointState),
                           ('/autodrive/roboracer_1/imu', Imu),
                           ('/autodrive/roboracer_1/odom', Odometry)]:
            rows = []
            query = 'select data from messages where topic_id=? order by id'
            for (blob,) in db.execute(query, (ids[topic],)):
                m = deserialize_message(blob, cls)
                t = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                if cls == JointState:
                    value = [.97*m.position[0]]
                elif cls == Imu:
                    value = [m.angular_velocity.z]
                else:
                    p, q = m.pose.pose.position, m.pose.pose.orientation
                    v = m.twist.twist.linear
                    yaw = np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    roll = np.arctan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
                    pitch = np.arcsin(np.clip(2*(q.w*q.y-q.z*q.x), -1., 1.))
                    value = [p.x, p.y, yaw, np.hypot(v.x, v.y), roll, pitch]
                rows.append([t, *value])
            series.append(np.asarray(rows))
        query = 'select data from messages where topic_id=? order by id'
        for (blob,) in db.execute(query, (ids['/nmpc/status'],)):
            d = json.loads(deserialize_message(blob, String).data)
            if not d.get('heartbeat'):
                control.append(d)
    faults = [d for d in control if d.get('fault') and 'body clearance' in d['fault']]
    if not faults:
        raise ValueError('recording has no body-clearance stop to audit')
    stop = faults[0]['stamp_s']
    t = np.arange(stop-2., stop+.3, .01)
    applied, gyro = [np.interp(t, a[:, 0], a[:, 1]) for a in series[:2]]
    truth = series[2]
    truth[:, 3] = np.unwrap(truth[:, 3])
    gt = np.array([np.interp(t, truth[:, 0], truth[:, i])
                   for i in range(1, truth.shape[1])])
    truth_rate = np.gradient(gaussian_filter1d(gt[2], 2.), .01)
    moving = [d for d in control if d.get('enabled') and d.get('speed_m_s', 0) > 1.]
    stamps = np.array([d['stamp_s'] for d in control])

    def values(key, default=0.):
        return np.interp(t, stamps, [default if d.get(key) is None else d[key] for d in control])

    speed = values('speed_m_s')
    kinematic = speed*np.tan(applied)/.33
    before = (t > stop-.8) & (t < stop-.15)
    report = dict(
        stop_stamp_s=stop, evaluation_only_ground_truth=True,
        moving_zero_throttle_samples=sum(d['throttle'] == 0 for d in moving),
        independent_heading_rate_vs_gyro_rms_rad_s=float(np.sqrt(
            np.mean((truth_rate[before]-gyro[before])**2))),
        before_stop_roll_pitch_max_abs_deg=np.rad2deg(
            np.max(abs(gt[4:6, before]), axis=1)).tolist(),
        before_stop_wheel_model_yaw_rate_rms_rad_s=float(np.sqrt(
            np.mean((kinematic[before]-gyro[before])**2))),
        caveat='one failed run; tire parameters and collision onset are not identified')
    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    x = t-stop
    axes[0].plot(x, values('steering_requested_rad'), label='requested angle before limits')
    axes[0].plot(x, applied, label='applied feedback (acquisition header)')
    axes[0].set_ylabel('Steering (rad)')
    axes[1].plot(x, gyro, label='IMU yaw rate')
    axes[1].plot(x, truth_rate, '--', label='independent Unity heading derivative')
    axes[1].plot(x, kinematic, ':', label='no-slip prediction from applied steering')
    axes[1].set_ylabel('Yaw rate (rad/s)')
    axes[2].plot(x, speed, label='controller speed estimate')
    axes[2].plot(x, gt[3], label='Unity speedometer (evaluation only)')
    axes[2].plot(x, values('speed_loop_reference_m_s'), '--', label='internal speed reference')
    axes[2].set_ylabel('Speed (m/s)')
    axes[3].plot(x, values('throttle'), label='throttle command')
    axes[3].plot(x, values('tracking_error_m'), label='path error (m)')
    axes[3].set_ylabel('Throttle / error')
    for ax in axes:
        ax.axvline(0., color='red', alpha=.6, label='body-clearance stop')
        ax.legend(loc='best', fontsize=8)
        ax.grid(alpha=.25)
    axes[-1].set_xlabel('Physical seconds relative to first body-clearance stop')
    fig.suptitle('Turn failure audit: commands versus measured vehicle response')
    fig.tight_layout()
    fig.savefig(recording/'turn_failure_audit.png', dpi=160)
    plt.close(fig)
    (recording/'turn_failure_audit.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording')
    args = parser.parse_args()
    print(json.dumps(audit(Path(args.recording)), indent=2))


if __name__ == '__main__':
    main()
