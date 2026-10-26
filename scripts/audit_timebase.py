"""Evaluation-only comparison of Unity physics time, host time and sensor-derived speed."""

import argparse
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', help='validate_mapping output directory')
    args = parser.parse_args()
    root = Path(args.recording)
    rows = [json.loads(s) for s in (root/'evaluation.jsonl').read_text().splitlines()]
    ratios = []
    for a, b in zip(rows, rows[1:]):
        dt = b['elapsed_s']-a['elapsed_s']
        ds = b.get('lap_time_s', 0)-a.get('lap_time_s', 0)
        if a.get('laps') == b.get('laps') and .01 < dt < .3 and 0 < ds < .5:
            ratios.append(ds/dt)
    series = {}
    with sqlite3.connect(next((root/'bag').glob('*.db3'))) as database:
        ids = dict(database.execute('select name,id from topics'))
        for topic, cls in [('/autodrive/roboracer_1/odom', Odometry),
                           ('/local_odometry/wheel_twist', TwistWithCovarianceStamped)]:
            values = []
            for data, in database.execute('select data from messages where topic_id=? '
                                          'order by timestamp', (ids[topic],)):
                message = deserialize_message(data, cls)
                stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
                linear = message.twist.twist.linear
                speed = math.hypot(linear.x, linear.y) if cls == Odometry else linear.x
                values.append([stamp, speed])
            series[topic] = np.asarray(values)
    wheels = series['/local_odometry/wheel_twist']
    truth = series['/autodrive/roboracer_1/odom']
    if not len(wheels) or not len(truth) or not ratios:
        raise ValueError('insufficient clock and velocity evidence')
    actual = np.interp(wheels[:, 0], truth[:, 0], truth[:, 1])
    good = (wheels[:, 1] > 1.) & (actual > 1.)
    if good.sum() < 20:
        raise ValueError('insufficient moving samples')
    report = dict(
        simulation_seconds_per_wall_second_p10_p50_p90=np.percentile(ratios, [10, 50, 90]).tolist(),
        simulator_speed_over_encoder_speed_p10_p50_p90=np.percentile(
            actual[good]/wheels[good, 1], [10, 50, 90]).tolist(),
        moving_samples=int(good.sum()),
        ground_truth='speedometer is evaluation only; never a running control input')
    (root/'timebase_audit.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
