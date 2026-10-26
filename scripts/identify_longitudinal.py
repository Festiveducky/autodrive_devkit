"""Sensor-only motor/drag and zero-throttle deceleration fit in simulation seconds."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from rclpy.serialization import deserialize_message
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import least_squares


def samples(bag):
    series = []
    with sqlite3.connect(next(Path(bag).glob('*.db3'))) as database:
        ids = dict(database.execute('select name,id from topics'))
        for topic, cls in [('/local_odometry/lidar_twist', TwistWithCovarianceStamped),
                           ('/autodrive/roboracer_1/throttle', Float32),
                           ('/autodrive/roboracer_1/imu', Imu)]:
            rows = []
            for receipt, data in database.execute(
                    'select timestamp,data from messages where topic_id=? order by timestamp',
                    (ids[topic],)):
                m = deserialize_message(data, cls)
                if cls == Float32:
                    stamp, value = receipt/1e9, m.data
                else:
                    stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                    value = m.angular_velocity.z if cls == Imu else m.twist.twist.linear.x
                rows.append([stamp, value])
            series.append(np.asarray(rows))
    start, end = max(a[0, 0] for a in series)+.25, min(a[-1, 0] for a in series)-.25
    t = np.arange(start, end, .02)
    velocity, throttle, yaw_rate = [gaussian_filter1d(np.interp(t, a[:, 0], a[:, 1]), 2.)
                                    for a in series]
    acceleration = np.gradient(velocity, .02)
    return np.c_[t, velocity, throttle, yaw_rate, acceleration]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('powered_bag')
    parser.add_argument('coasting_bag')
    parser.add_argument('output')
    args = parser.parse_args()
    a = samples(args.powered_bag)
    # Integral regression avoids differentiating the scan-velocity noise. Fit
    # delta_v = A*integral(throttle)-B*integral(v)-C*duration over 0.4 s windows.
    features, targets = [], []
    for start in range(0, len(a)-21, 5):
        window = a[start:start+21]
        if (window[:, 1].min() <= .3 or window[:, 2].min() <= .01
                or abs(window[:, 3]).max() >= .25):
            continue
        features.append([float(np.trapz(window[:, 2], dx=.02)),
                         -float(np.trapz(window[:, 1], dx=.02)), -.4])
        targets.append(window[-1, 1]-window[0, 1])
    x, target = np.asarray(features), np.asarray(targets)
    split = int(.6*len(x))
    if split < 30:
        raise ValueError('insufficient powered straight-motion evidence')
    fit = least_squares(lambda p: x[:split]@p-target[:split], [30., 1.2, .1],
                        bounds=([1., 0., 0.], [200., 20., 5.]), loss='soft_l1', f_scale=.5)
    condition = float(np.linalg.cond(x[:split]))
    error = float(np.sqrt(np.mean((x[split:]@fit.x-target[split:])**2)))
    residual = x[:split]@fit.x-target[:split]
    variance = max(.02**2, float(residual@residual)/max(1, split-3))
    uncertainty = np.sqrt(np.maximum(0., np.diag(variance*np.linalg.pinv(x[:split].T@x[:split]))))
    c = samples(args.coasting_bag)
    coast = c[(c[:, 2] < .001) & (c[:, 1] > .3) & (c[:, 4] < -.1)]
    deceleration = np.percentile(-coast[:, 4], [10, 50, 90]).tolist() if len(coast) else None
    report = dict(motor_acceleration_gain=float(fit.x[0]), linear_drag=float(fit.x[1]),
                  rolling_drag=float(fit.x[2]), design_condition=condition,
                  heldout_delta_speed_rms_m_s=error, powered_windows=len(x),
                  parameter_standard_error=uncertainty.tolist(),
                  powered_accepted=bool(condition < 1000 and error < .3
                                        and uncertainty[0] < .5*fit.x[0]),
                  zero_throttle_deceleration_p10_p50_p90_m_s2=deceleration,
                  zero_throttle_samples=len(coast), ground_truth_used=False,
                  caveat='zero-throttle behavior may differ from positive-throttle motor law')
    Path(args.output).write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
