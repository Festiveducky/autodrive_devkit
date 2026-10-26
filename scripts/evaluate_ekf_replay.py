"""Replay recorded sensor inputs through the real EKF in an isolated ROS domain.

Ground truth is used only to score output; it is never published to the filter.
Run with ROS_DOMAIN_ID=82 while the live car is disabled. Receipt intervals and
measurement header delays are preserved. Output is aligned once at the first pose.
"""

import argparse
import json
import math
from pathlib import Path
import sqlite3
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import TwistWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster
import yaml


def pose(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    return [p.x, p.y, 2*math.atan2(q.z, q.w)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('config')
    parser.add_argument('output')
    parser.add_argument('--yaw-noise', type=float)
    parser.add_argument('--rate-noise', type=float)
    parser.add_argument('--position-noise', type=float)
    parser.add_argument('--velocity-noise', type=float)
    parser.add_argument('--duration', type=float)
    args = parser.parse_args()
    config = yaml.safe_load(Path(args.config).read_text())
    params = config['local_odometry_ekf']['ros__parameters']
    params['publish_tf'] = False
    covariance = np.array(params['process_noise_covariance'], dtype=float).reshape(15, 15)
    for index, value in [(5, args.yaw_noise), (11, args.rate_noise)]:
        if value is not None:
            covariance[index, index] = value
    for indices, value in [((0, 1), args.position_noise), ((6, 7), args.velocity_noise)]:
        if value is not None:
            for index in indices:
                covariance[index, index] = value
    params['process_noise_covariance'] = covariance.ravel().tolist()
    inputs = {'/local_odometry/lidar_odometry': Odometry,
              '/local_odometry/wheel_twist': TwistWithCovarianceStamped,
              '/local_odometry/imu': Imu}
    events, truth = [], []
    with sqlite3.connect(next(Path(args.bag).glob('*.db3'))) as db:
        ids = dict(db.execute('select name,id from topics'))
        for topic, cls in {**inputs, '/autodrive/roboracer_1/odom': Odometry}.items():
            for stamp, data in db.execute(
                    'select timestamp,data from messages where topic_id=? order by timestamp',
                    (ids[topic],)):
                message = deserialize_message(data, cls)
                if topic in inputs:
                    events.append((stamp/1e9, topic, message))
                else:
                    t = message.header.stamp.sec+message.header.stamp.nanosec/1e9
                    truth.append([t, *pose(message)])
    events.sort(key=lambda e: e[0])
    ground = np.array(truth)
    ground[:, 3] = np.unwrap(ground[:, 3])
    first = events[0][0]
    if args.duration is not None:
        events = [event for event in events if event[0]-first <= args.duration]
    rclpy.init()
    node = rclpy.create_node('ekf_recording_replay')
    pubs = {topic: node.create_publisher(cls, topic, 20) for topic, cls in inputs.items()}
    results = []
    sub = node.create_subscription(Odometry, '/replay/filtered',
                                   lambda m: results.append(m), 100)
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'roboracer_1', 'imu'
    transform.transform.rotation.w = 1.
    broadcaster.sendTransform(transform)
    root = Path(args.output)
    root.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as directory:
        cfg = Path(directory)/'ekf.yaml'
        cfg.write_text(yaml.safe_dump(config))
        with (root/'ekf.log').open('w') as log:
            process = subprocess.Popen([
                '/opt/ros/humble/lib/robot_localization/ekf_node', '--ros-args',
                '-r', '__node:=local_odometry_ekf', '--params-file', str(cfg),
                '-r', 'odometry/filtered:=/replay/filtered'], stdout=log, stderr=subprocess.STDOUT)
            try:
                end = time.monotonic()+1.5
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.01)
                start = node.get_clock().now().nanoseconds/1e9
                offset = start-first
                for receipt, topic, message in events:
                    deadline = start+receipt-first
                    while node.get_clock().now().nanoseconds/1e9 < deadline:
                        rclpy.spin_once(node, timeout_sec=.002)
                    old = message.header.stamp.sec+message.header.stamp.nanosec/1e9
                    message.header.stamp = rclpy.time.Time(seconds=old+offset).to_msg()
                    pubs[topic].publish(message)
                    rclpy.spin_once(node, timeout_sec=0.)
                end = time.monotonic()+.2
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.005)
                estimated = np.array([[m.header.stamp.sec+m.header.stamp.nanosec/1e9-offset,
                                       *pose(m)] for m in results])
                estimated[:, 3] = np.unwrap(estimated[:, 3])
                expected = np.column_stack([np.interp(estimated[:, 0], ground[:, 0], ground[:, i])
                                            for i in (1, 2, 3)])
                angle = estimated[0, 3]-expected[0, 2]
                rotation = np.array([[math.cos(angle), -math.sin(angle)],
                                     [math.sin(angle), math.cos(angle)]])
                expected[:, :2] = ((expected[:, :2]-expected[0, :2])@rotation.T
                                   + estimated[0, 1:3])
                expected[:, 2] += angle
                error = estimated[:, 1:]-expected
                mask = estimated[:, 0] <= ground[-1, 0]
                error = error[mask]
                report = {'bag': args.bag, 'yaw_noise': float(covariance[5, 5]),
                          'rate_noise': float(covariance[11, 11]), 'samples': len(error),
                          'position_noise': float(covariance[0, 0]),
                          'velocity_noise': float(covariance[6, 6]),
                          'position_rms_m': float(np.sqrt(np.mean(
                              np.sum(error[:, :2]**2, axis=1)))),
                          'yaw_rms_rad': float(np.sqrt(np.mean(error[:, 2]**2))),
                          'yaw_max_rad': float(np.max(np.abs(error[:, 2])))}
                (root/'report.json').write_text(json.dumps(report, indent=2)+'\n')
                np.savez(root/'replay.npz', estimated=estimated, expected=expected)
                print(json.dumps(report), flush=True)
            finally:
                process.terminate()
                process.wait(timeout=5)
                node.destroy_node()
                rclpy.shutdown()
    assert sub is not None


if __name__ == '__main__':
    main()
