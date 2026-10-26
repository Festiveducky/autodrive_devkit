"""Replay actual sensor callback ordering in an isolated ROS domain; never drive."""

import argparse
import json
import os
from pathlib import Path
import sqlite3

import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState, LaserScan

from autodrive_roboracer.local_odometry_node import LocalOdometryNode, stamp_seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording')
    parser.add_argument('output')
    parser.add_argument('calibration')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        parser.error('set an isolated ROS_DOMAIN_ID; this tool publishes diagnostic odometry')
    root, output = Path(args.recording), Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=['--ros-args', '-p', f'output_dir:={output}',
                     '-p', f'encoder_calibration_file:={args.calibration}', '--log-level', 'error'])
    node = LocalOdometryNode()
    rejections, processed = [], 0
    prefix = '/autodrive/roboracer_1/'
    types = {prefix+'imu': Imu, prefix+'left_encoder': JointState,
             prefix+'right_encoder': JointState, prefix+'lidar': LaserScan}
    try:
        with sqlite3.connect(next((root/'bag').glob('*.db3'))) as database:
            names = dict(database.execute('select id,name from topics'))
            # Message IDs retain arrival order even when /clock gives several
            # packets the same bag timestamp. Do not sort by acquisition headers.
            for topic_id, data in database.execute(
                    'select topic_id,data from messages order by id'):
                name = names[topic_id]
                if name not in types:
                    continue
                message = deserialize_message(data, types[name])
                if name.endswith('imu'):
                    node.imu(message)
                elif name.endswith('encoder'):
                    node.encoder('left' if 'left_' in name else 'right', message)
                else:
                    processed += 1
                    old_rejected = node.rejected
                    previous = node.previous
                    stamp = stamp_seconds(message)
                    prior = None if previous is None else node.motion_prior(previous[0], stamp)
                    node.scan(message)
                    if node.rejected != old_rejected:
                        rejections.append(dict(stamp_s=stamp,
                                               previous_stamp_s=(None if previous is None
                                                                 else previous[0]),
                                               prior=None if prior is None else prior.tolist(),
                                               quality=node.quality))
        report = dict(processed=processed, accepted=node.accepted, rejected=node.rejected,
                      rejections=rejections, encoder_scale=node.scale.scale,
                      caveat='bag arrival ordering approximates frontend callback ordering')
        (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    finally:
        node.log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
