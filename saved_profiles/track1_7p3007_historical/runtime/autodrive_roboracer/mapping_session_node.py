"""Monitor scan/map agreement and save occupancy plus serialized SLAM graphs."""

import json
from collections import deque
import math
from pathlib import Path
import time

import numpy as np
from scipy.ndimage import distance_transform_edt
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException

from autodrive_roboracer.local_odometry import rotation, scan_points, compose
from autodrive_roboracer.ros_timing import wall_timer
from autodrive_roboracer.map_io import save_occupancy


class MappingSessionNode(Node):
    """Tracking quality is separate from a reviewed, complete track map."""

    def __init__(self):
        super().__init__('mapping_session')
        self.declare_parameter('output_dir', str(Path.home() / 'roboracer_mapping'))
        self.declare_parameter('mode', 'mapping')
        self.declare_parameter('localization_health_topic', '')
        self.root = Path(str(self.get_parameter('output_dir').value)).expanduser()
        self.root.mkdir(parents=True, exist_ok=True)
        self.scan = self.grid = self.field = None
        self.scans = deque(maxlen=10)
        self.corrected_poses = deque(maxlen=10)
        self.scan_receipt = -math.inf
        self.map_tf_receipt = -math.inf
        self.buffer = Buffer()
        # Keep TF callbacks independent of occupancy-grid processing and disk writes.
        self.listener = TransformListener(self.buffer, None, spin_thread=True)
        self.status = {}
        self.localization_health, self.localization_receipt = None, -math.inf
        self.distance = 0.0
        self.start_pose = self.last_pose = None
        self.saving = False
        self.save_status = 'not requested'
        self.log = (self.root / f'mapping_{time.time_ns()}.jsonl').open('x')
        self.pub = self.create_publisher(String, '/mapping_session/status', 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/autodrive/roboracer_1/lidar',
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        topic = str(self.get_parameter('localization_health_topic').value)
        if topic:
            self.localization_health = {}
            self.create_subscription(String, topic, self.on_localization_health, 1)
            self.create_subscription(PoseWithCovarianceStamped, '/pose',
                                     lambda m: self.corrected_poses.append(m),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.graph_client = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.create_service(Trigger, '/mapping_session/save', self.save)
        wall_timer(self, .2, self.report)

    def on_scan(self, msg):
        self.scan_receipt = time.monotonic()
        self.scans.append((self.scan_receipt, msg))

    def on_localization_health(self, msg):
        self.localization_health, self.localization_receipt = json.loads(msg.data), time.monotonic()

    def on_tf(self, msg):
        if any(t.header.frame_id == 'map' and t.child_frame_id == 'odom'
               for t in msg.transforms):
            self.map_tf_receipt = time.monotonic()

    @staticmethod
    def planar(transform):
        t, q = transform.transform.translation, transform.transform.rotation
        return np.array([t.x, t.y, 2 * math.atan2(q.z, q.w)])

    def on_map(self, msg):
        if msg.info.width * msg.info.height != len(msg.data) or msg.info.resolution <= 0:
            return
        data = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        if not np.any(data >= 65):
            return
        self.grid = msg
        # SLAM crops the raster to observed cells. Returns just beyond the last
        # pixel still need distance to the actual occupied edge, not infinity.
        # This padding is only a query domain; it creates no occupied/free map cells.
        self.field_padding = math.ceil(.2/msg.info.resolution)
        self.field = distance_transform_edt(np.pad(
            data < 65, self.field_padding, constant_values=True)) * msg.info.resolution

    def report(self):
        agreement = 0.0
        fresh = False
        candidate = False
        reason = 'tracking'
        # Let the EKF publish transforms for this scan; never extrapolate a pose.
        self.scan, corrected = None, None
        for receipt, scan in reversed(self.scans):
            if self.localization_health is not None:
                corrected = next((p for p in reversed(self.corrected_poses)
                                  if p.header.stamp == scan.header.stamp), None)
                if corrected is not None and .06 <= time.monotonic()-receipt <= .35:
                    self.scan = scan
                    break
                continue
            if (0.06 <= time.monotonic() - receipt <= 0.35
                    and self.buffer.can_transform(
                        'odom', 'lidar', rclpy.time.Time.from_msg(scan.header.stamp))):
                self.scan = scan
                break
        try:
            if self.scan is None or self.grid is None:
                raise ValueError('waiting for map and scan')
            # SLAM's global correction is held between graph updates, including
            # while stationary. Its header is not the odometry acquisition time.
            if corrected is not None:
                p, q = corrected.pose.pose.position, corrected.pose.pose.orientation
                base = np.array([p.x, p.y, 2*math.atan2(q.z, q.w)])
                mount = self.planar(self.buffer.lookup_transform(
                    'roboracer_1', 'lidar', rclpy.time.Time()))
                pose = compose(base, mount)
            else:
                correction = self.planar(self.buffer.lookup_transform(
                    'map', 'odom', rclpy.time.Time()))
                local = self.planar(self.buffer.lookup_transform(
                    'odom', 'lidar', rclpy.time.Time.from_msg(self.scan.header.stamp)))
                pose = compose(correction, local)
            yaw = pose[2]
            points = scan_points(self.scan.ranges, self.scan.angle_min,
                                 self.scan.angle_increment, self.scan.range_min,
                                 self.scan.range_max, stride=6)
            world = points @ rotation(yaw).T + pose[:2]
            origin = self.grid.info.origin
            angle = 2 * math.atan2(origin.orientation.z, origin.orientation.w)
            cells = np.floor(((world - [origin.position.x, origin.position.y])
                              @ rotation(angle)) / self.grid.info.resolution).astype(int)
            cells += self.field_padding
            inside = ((cells[:, 0] >= 0) & (cells[:, 0] < self.field.shape[1])
                      & (cells[:, 1] >= 0) & (cells[:, 1] < self.field.shape[0]))
            distances = np.full(len(points), math.inf)
            distances[inside] = self.field[cells[inside, 1], cells[inside, 0]]
            agreement = float(np.mean(distances < 0.15)) if len(points) >= 35 else 0.0
            fresh = (time.monotonic() - self.scan_receipt < 0.3
                     and time.monotonic() - self.map_tf_receipt < 0.6 and agreement >= 0.6)
            if self.localization_health is not None:
                fresh = (fresh and time.monotonic()-self.localization_receipt < .5
                         and self.localization_health.get('tracking_valid', False))
                if not fresh:
                    reason = self.localization_health.get('reason', 'map localizer unavailable')
            if self.start_pose is None:
                self.start_pose = pose
            if self.last_pose is not None:
                step = np.linalg.norm(pose[:2] - self.last_pose[:2])
                if step < 0.5:
                    self.distance += float(step)
            self.last_pose = pose
            angle_error = math.atan2(math.sin(yaw - self.start_pose[2]),
                                     math.cos(yaw - self.start_pose[2]))
            candidate = bool(self.distance > 15 and
                             np.linalg.norm(pose[:2] - self.start_pose[:2]) < 0.75
                             and abs(angle_error) < 0.4 and fresh)
        except (TransformException, ValueError) as exc:
            reason = str(exc)
        self.status = {'stamp_s': self.get_clock().now().nanoseconds / 1e9,
                       'mode': self.get_parameter('mode').value,
                       'tracking_valid': bool(fresh), 'reason': reason,
                       'scan_map_agreement': agreement,
                       'distance_traveled_m': self.distance, 'return_to_start_candidate': candidate,
                       'map_reviewed_complete': False, 'save_status': self.save_status}
        text = json.dumps(self.status, allow_nan=False)
        self.pub.publish(String(data=text))
        self.log.write(text + '\n')
        self.log.flush()

    def save(self, request, response):
        if self.saving or self.grid is None or not self.graph_client.service_is_ready():
            response.success, response.message = False, 'map/services unavailable or save pending'
            return response
        self.saving = True
        grid = self.grid
        prefix = str(self.root / ('track_' + str(time.time_ns())))
        self.save_status = 'pending: ' + prefix
        graph = SerializePoseGraph.Request()
        graph.filename = prefix
        future = self.graph_client.call_async(graph)

        def complete(result):
            try:
                reply = result.result()
                if reply.result != 0:
                    raise RuntimeError(f'graph save returned {reply.result}')
                p, q = grid.info.origin.position, grid.info.origin.orientation
                save_occupancy(prefix, np.asarray(grid.data).reshape(
                    grid.info.height, grid.info.width), grid.info.resolution,
                    [p.x, p.y, 2*math.atan2(q.z, q.w)])
                artifacts = {suffix: Path(prefix + suffix).is_file()
                             for suffix in ('.posegraph', '.data', '.yaml', '.pgm')}
                manifest = dict(self.status, artifacts=artifacts, prefix=prefix,
                                map_reviewed_complete=False)
                Path(prefix + '.manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
                if not all(artifacts.values()):
                    raise RuntimeError('missing saved artifacts: ' + str(artifacts))
                self.save_status = 'saved draft: ' + prefix
            except Exception as exc:
                self.save_status = 'failed: ' + str(exc)
            self.saving = False

        future.add_done_callback(complete)
        response.success = True
        response.message = 'save requested; check /mapping_session/status: ' + prefix
        return response


def main(args=None):
    rclpy.init(args=args)
    node = MappingSessionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
