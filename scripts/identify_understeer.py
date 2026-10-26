"""Sensor-only held-out test of speed-dependent steering; requires simulation-time bag."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from rclpy.serialization import deserialize_message
from scipy.optimize import least_squares


def identify(bag, wheelbase=.33, steering_gain=.97):
    values = {}
    with sqlite3.connect(next(Path(bag).glob('*.db3'))) as database:
        ids = dict(database.execute('select name,id from topics'))
        if '/clock' not in ids:
            raise ValueError('simulation clock recording required')
        for topic, cls in [('/local_odometry/wheel_twist', TwistWithCovarianceStamped),
                           ('/autodrive/roboracer_1/imu', Imu),
                           ('/autodrive/roboracer_1/steering', Float32)]:
            series = []
            for receipt, data in database.execute('select timestamp,data from messages '
                                                  'where topic_id=? order by timestamp',
                                                  (ids[topic],)):
                m = deserialize_message(data, cls)
                if cls == Float32:
                    stamp, value = receipt/1e9, m.data*steering_gain
                else:
                    stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                    value = (m.angular_velocity.z if cls == Imu else m.twist.twist.linear.x)
                    if cls != Imu:
                        stamp -= .05  # Effective midpoint of the 0.1 s encoder average.
                series.append([stamp, value])
            values[topic] = np.asarray(series)
    start = max(a[0, 0] for a in values.values())+.2
    end = min(a[-1, 0] for a in values.values())-.2
    t = np.arange(start, end, .05)
    v, r, delta = [np.interp(t, values[name][:, 0], values[name][:, 1])
                   for name in values]
    selected = ((v > 1.) & (abs(r) > .25) & (abs(delta) > .035)
                & (abs(np.gradient(v, .05)) < .6)
                & (abs(np.gradient(delta, .05)) < .15)
                & (np.sign(r) == np.sign(delta)))
    v, r, delta, t = [a[selected] for a in (v, r, delta, t)]
    if len(v) < 40:
        raise ValueError('insufficient steady turning evidence')
    split = max(20, int(.6*len(v)))

    def predict(k, sl):
        return v[sl]*np.tan(delta[sl])/(wheelbase+k*v[sl]**2)

    fit = least_squares(lambda k: predict(k[0], slice(0, split))-r[:split], [.001],
                        bounds=([0.], [.05]), loss='soft_l1', f_scale=.1)
    k = float(fit.x[0])
    baseline = float(np.sqrt(np.mean((predict(0., slice(split, None))-r[split:])**2)))
    learned = float(np.sqrt(np.mean((predict(k, slice(split, None))-r[split:])**2)))
    return dict(understeer_coefficient_s2_per_m=k, samples=len(v), train=split,
                held_out=len(v)-split, speed_range_m_s=[float(v.min()), float(v.max())],
                held_out_yaw_rate_rms_prior_rad_s=baseline,
                held_out_yaw_rate_rms_learned_rad_s=learned,
                accepted=bool(learned < .8*baseline and k < .049),
                model='yaw_rate = v*tan(delta)/(wheelbase + K*v^2)',
                ground_truth_used=False, friction_identified=False)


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
