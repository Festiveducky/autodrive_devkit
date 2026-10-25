"""Fit effective front steering gain from sensor-only motion and actuator feedback.

python3 scripts/identify_steering.py BAG_DIRECTORY OUTPUT.json
No simulator odometry or IPS is read. Tire/drag parameters remain unidentifiable here.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from rclpy.serialization import deserialize_message


def identify(bag, wheelbase=.33, prior=.52):
    database = next(Path(bag).glob('*.db3'))
    poses, steering = [], []
    with sqlite3.connect(database) as connection:
        ids = dict(connection.execute('select name,id from topics'))
        for topic in ('/local_odometry/lidar_odometry', '/autodrive/roboracer_1/steering'):
            for stamp, data in connection.execute(
                    'select timestamp,data from messages where topic_id=? order by timestamp',
                    (ids[topic],)):
                if topic.endswith('steering'):
                    steering.append([stamp/1e9, deserialize_message(data, Float32).data])
                else:
                    message = deserialize_message(data, Odometry)
                    p, q = message.pose.pose.position, message.pose.pose.orientation
                    poses.append([message.header.stamp.sec+message.header.stamp.nanosec/1e9,
                                  p.x, p.y, 2*math.atan2(q.z, q.w)])
    p, u = np.asarray(poses), np.asarray(steering)
    if len(p) < 30 or len(u) < 30:
        raise ValueError('insufficient raw scan odometry or steering feedback')
    p[:, 3] = np.unwrap(p[:, 3])
    rows = []
    for i in range(len(p)):
        j = np.searchsorted(p[:, 0], p[i, 0]+.3)
        if j >= len(p):
            continue
        dt = p[j, 0]-p[i, 0]
        if not .25 < dt < .45:
            continue
        velocity = np.linalg.norm(p[j, 1:3]-p[i, 1:3])/dt
        rate = (p[j, 3]-p[i, 3])/dt
        command = np.interp((p[i, 0]+p[j, 0])/2, u[:, 0], u[:, 1])
        delta = math.atan(wheelbase*rate/max(velocity, .05))
        if velocity > .3 and abs(command) > .15 and delta*command > 0:
            rows.append([delta/command, velocity, rate, command])
    if len(rows) < 30:
        raise ValueError('insufficient steering excitation')
    samples = np.array(rows)
    split = int(.7*len(samples))
    gain = float(np.median(samples[:split, 0]))
    mad = float(np.median(np.abs(samples[:split, 0]-gain))/gain)
    held = samples[split:]
    predict = held[:, 1]*np.tan(gain*held[:, 3])/wheelbase
    baseline = held[:, 1]*np.tan(prior*held[:, 3])/wheelbase
    error = float(np.sqrt(np.mean((predict-held[:, 2])**2)))
    baseline_error = float(np.sqrt(np.mean((baseline-held[:, 2])**2)))
    return {'source_bag': str(Path(bag).resolve()),
            'metadata_sha256': hashlib.sha256((Path(bag)/'metadata.yaml').read_bytes()).hexdigest(),
            'steering_feedback_gain_rad_per_feedback_unit': gain,
            'relative_median_spread': mad,
            'samples': len(rows), 'held_out_yaw_rate_rmse_rad_s': error,
            'prior_yaw_rate_rmse_rad_s': baseline_error,
            'usable': bool(.2 < gain < 1.3 and mad < .15 and error < baseline_error),
            'wheelbase_m': wheelbase, 'tires_identified': False, 'friction_identified': False,
            'limitations': ('Overlapping windows; low-speed effective kinematic fit, '
                            'not a tire model.')}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()
    result = identify(args.bag)
    Path(args.output).write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
