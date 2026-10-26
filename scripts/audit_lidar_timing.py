"""Identify relative LiDAR/gyro acquisition timing from held-out sensor-only turns."""

import argparse
import json
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import Imu
from rclpy.serialization import deserialize_message
from scipy.ndimage import gaussian_filter1d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()
    series = {}
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as database:
        ids = dict(database.execute('select name,id from topics'))
        for topic, cls in [('/pose', PoseWithCovarianceStamped),
                           ('/autodrive/roboracer_1/imu', Imu)]:
            rows = []
            for data, in database.execute('select data from messages where topic_id=? '
                                          'order by timestamp', (ids[topic],)):
                m = deserialize_message(data, cls)
                stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
                if cls == Imu:
                    value = m.angular_velocity.z
                else:
                    q = m.pose.pose.orientation
                    value = 2*np.arctan2(q.z, q.w)
                rows.append([stamp, value])
            series[topic] = np.asarray(rows)
    pose, imu = series.values()
    pose[:, 1] = np.unwrap(pose[:, 1])
    t = np.arange(max(pose[0, 0], imu[0, 0])+.3,
                  min(pose[-1, 0], imu[-1, 0])-.3, .01)
    map_rate = gaussian_filter1d(np.gradient(np.interp(t, pose[:, 0], pose[:, 1]), .01), 3.)
    rate = gaussian_filter1d(np.interp(t, imu[:, 0], imu[:, 1]), 3.)
    train = np.arange(len(t)) < .6*len(t)
    turning = abs(rate) > .3
    rows = []
    for lag in np.arange(-.1, .2001, .002):
        prediction = np.interp(t-lag, t, rate)
        error = prediction-map_rate
        rows.append(dict(lag_s=float(lag),
                         train_rms=float(np.sqrt(np.mean(error[train & turning]**2))),
                         heldout_rms=float(np.sqrt(np.mean(error[~train & turning]**2)))))
    best = min(rows, key=lambda row: row['train_rms'])
    baseline = min(rows, key=lambda row: abs(row['lag_s']))
    report = dict(best=best, zero_lag=baseline, ground_truth_used=False,
                  interpretation='positive lag means scan-map yaw is older than its header',
                  accepted=bool(0 < best['lag_s'] < .15
                                and best['heldout_rms'] < .8*baseline['heldout_rms']))
    Path(args.output).write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
