"""Test applied-wheel-angle to body-yaw dynamics with sensor acquisition headers.

Read-only, after stopping the vehicle. A held-out improvement is required before
considering extra preview. This identifies response over observed speeds, not grip.
"""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.serialization import deserialize_message
from scipy.signal import lfilter
from sensor_msgs.msg import Imu, JointState


def identify(bag):
    series = []
    with sqlite3.connect(next(Path(bag).glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        for name, cls in [('wheel_twist', TwistWithCovarianceStamped),
                          ('imu', Imu), ('steering_state', JointState)]:
            topic = ('/local_odometry/' if name == 'wheel_twist'
                     else '/autodrive/roboracer_1/')+name
            rows = []
            query = 'select data from messages where topic_id=? order by id'
            for (data,) in db.execute(query, (ids[topic],)):
                m = deserialize_message(data, cls)
                stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                if name == 'wheel_twist':
                    stamp -= .05  # Midpoint of encoder speed's 0.1 s averaging interval.
                    value = m.twist.twist.linear.x
                elif name == 'imu':
                    value = m.angular_velocity.z
                else:
                    value = .97*m.position[0]
                rows.append((stamp, value))
            a = np.asarray(rows)
            if len(a) < 100 or np.any(np.diff(a[:, 0]) < 0):
                raise ValueError('insufficient or reversed acquisition-time samples')
            series.append(a)
    dt = .01
    t = np.arange(max(a[0, 0] for a in series)+.3,
                  min(a[-1, 0] for a in series)-.3, dt)
    v, measured, delta = [np.interp(t, a[:, 0], a[:, 1]) for a in series]
    equilibrium = v*np.tan(delta)/.33
    moving = (v > 1.) & (v < 6.)
    split = int(len(t)*.6)
    train, held = moving.copy(), moving.copy()
    train[split:], held[:split] = False, False
    if min(train.sum(), held.sum()) < 200:
        raise ValueError('insufficient moving train/held-out evidence')

    def score(delay, tau):
        u = np.interp(t-delay, t, equilibrium)
        alpha = np.exp(-dt/tau)
        predicted, _ = lfilter([1-alpha], [1., -alpha], u, zi=[alpha*measured[0]])
        gain = float(np.clip(predicted[train]@measured[train]
                             / max(1e-9, predicted[train]@predicted[train]), .5, 1.5))
        error = gain*predicted-measured
        return dict(delay_s=float(delay), time_constant_s=float(tau), steady_gain=gain,
                    train_rms_rad_s=float(np.sqrt(np.mean(error[train]**2))),
                    heldout_rms_rad_s=float(np.sqrt(np.mean(error[held]**2))))

    candidates = [score(d, tau) for d in np.arange(0., .151, .01)
                  for tau in (.005, .01, .02, .03, .05, .075, .1, .15, .2, .3, .4)]
    best = min(candidates, key=lambda c: c['train_rms_rad_s'])
    instantaneous = score(0., .005)
    return dict(best=best, instantaneous=instantaneous,
                speed_range_m_s=[float(v[moving].min()), float(v[moving].max())],
                accepted=bool(best['heldout_rms_rad_s'] < .8*instantaneous['heldout_rms_rad_s']
                              and best['delay_s'] < .15 and best['time_constant_s'] < .4),
                ground_truth_used=False, grip_limit_identified=False,
                model='tau*dr/dt+r = gain*v*tan(applied_delta(t-delay))/wheelbase',
                caveat='chronological held-out data; speed extrapolation unproven')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()
    report = identify(args.bag)
    Path(args.output).write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
