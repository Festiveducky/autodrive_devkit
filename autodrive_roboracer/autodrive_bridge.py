#!/usr/bin/env python3

################################################################################

# Copyright (c) 2026, Tinker Twins
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

################################################################################

# ROS 2 module imports
import rclpy # ROS 2 client library (rcl) for Python (built on rcl C API)
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy # Quality of Service (tune communication between nodes)
import tf2_ros # ROS bindings for tf2 library to handle transforms
from std_msgs.msg import Int32, Float32, Header, String # ROS standard messages
from geometry_msgs.msg import Point, TransformStamped # Point and TransformStamped message classes
from sensor_msgs.msg import JointState, Imu, LaserScan, Image # JointState, Imu, LaserScan and Image message classes
from nav_msgs.msg import Odometry # Odometry message class
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from autodrive_roboracer.simulator_clock import SimulatorClock
from tf_transformations import quaternion_from_euler # Euler angle representation to quaternion representation
from threading import Thread # Thread-based parallelism

# Python module imports
from cv_bridge import CvBridge # ROS bridge for opencv library to handle images
from gevent import pywsgi # Pure-Python gevent-friendly WSGI server
from geventwebsocket.handler import WebSocketHandler # Handler for WebSocket messages and lifecycle events
import socketio # Socket.IO realtime client and server
import numpy as np # Scientific computing
import base64 # Base64 binary-to-text encoding/decoding scheme
from io import BytesIO # Manipulate bytes data in memory
from PIL import Image # Python Imaging Library's (PIL's) Image module
import gzip # Inbuilt module to compress and decompress data and files
import signal
import json
from autodrive_roboracer.race_records import lap_state
import autodrive_roboracer.config as config # AutoDRIVE Ecosystem ROS 2 configuration for RoboRacer vehicle
from autodrive_roboracer.command_safety_ros import CommandSafetyAdapter, CommandSafetyExecutor

simulator_time = SimulatorClock()
clock_publisher = None
packet_stamp = None


def sensor_stamp():
    """Every sensor in one packet shares its physical simulation timestamp."""
    return packet_stamp if packet_stamp is not None else autodrive_bridge.get_clock().now().to_msg()


def prepare_packet_clock(data):
    if autodrive_bridge.get_parameter('use_simulator_clock').value is not True:
        return True
    global packet_stamp
    ns, fresh = simulator_time.update(int(float(data['V1 Lap Count'])),
                                      float(data['V1 Lap Time']), float(data['V1 Last Lap Time']))
    packet_stamp = Time(sec=ns//1_000_000_000, nanosec=ns % 1_000_000_000)
    clock_publisher.publish(Clock(clock=packet_stamp))
    return fresh


def send_commands():
    state = command_safety.snapshot()
    autodrive.throttle_command = state['throttle']
    autodrive.steering_command = state['steering']
    sio.emit('Bridge', data={'V1 Throttle': str(state['throttle']),
                             'V1 Steering': str(state['steering']),
                             'V1 Reset': str(autodrive.reset_command)})

################################################################################

# AutoDRIVE class
class AutoDRIVE:
    def __init__(self):
        # Vehicle data
        self.id                       = 1
        self.throttle                 = 0
        self.steering                 = 0
        self.encoder_angles           = np.zeros(2, dtype=float)
        self.position                 = np.zeros(3, dtype=float)
        self.orientation_quaternion   = np.zeros(4, dtype=float)
        self.angular_velocity         = np.zeros(3, dtype=float)
        self.linear_velocity          = np.zeros(3, dtype=float)
        self.linear_acceleration      = np.zeros(3, dtype=float)
        self.lidar_scan_rate          = 40
        self.lidar_range_array        = np.zeros(1080, dtype=float)
        self.lidar_intensity_array    = np.asarray([])
        self.front_camera_image       = np.zeros((192, 108, 3), dtype=np.uint8)
        # Race data
        self.lap_count       = 0
        self.lap_time        = 0
        self.last_lap_time   = 0
        self.best_lap_time   = 0
        self.collision_count = 0
        # Vehicle commands
        self.throttle_command = 0.0 # [-1, 1]
        self.steering_command = 0.0 # [-1, 1]
        # Simulation commands
        self.reset_command = False # True or False

################################################################################

# Global declarations
global autodrive_bridge, cv_bridge, publishers, transform_broadcaster
autodrive = AutoDRIVE()
command_safety = None

#########################################################
# ROS 2 MESSAGE GENERATING FUNCTIONS
#########################################################

def create_int_msg(i, val):
    i.data = int(val)
    return i

def create_float_msg(f, val):
    f.data = float(val)
    return f

def create_joint_state_msg(js, joint_angle, joint_name, frame_id):
    js.header = Header()
    js.header.stamp = sensor_stamp()
    js.header.frame_id = frame_id
    js.name = [joint_name]
    js.position = [joint_angle]
    js.velocity = []
    js.effort = []
    return js

def create_point_msg(p, position):
    p.x = position[0]
    p.y = position[1]
    p.z = position[2]
    return p

def create_imu_msg(imu, orientation_quaternion, angular_velocity, linear_acceleration):
    imu.header = Header()
    imu.header.stamp = sensor_stamp()
    imu.header.frame_id = 'imu'
    imu.orientation.x = orientation_quaternion[0]
    imu.orientation.y = orientation_quaternion[1]
    imu.orientation.z = orientation_quaternion[2]
    imu.orientation.w = orientation_quaternion[3]
    imu.orientation_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.angular_velocity.x = angular_velocity[0]
    imu.angular_velocity.y = angular_velocity[1]
    imu.angular_velocity.z = angular_velocity[2]
    imu.angular_velocity_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    imu.linear_acceleration.x = linear_acceleration[0]
    imu.linear_acceleration.y = linear_acceleration[1]
    imu.linear_acceleration.z = linear_acceleration[2]
    imu.linear_acceleration_covariance = [0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0025]
    return imu

def create_odom_msg(odom, position, orientation_quaternion, linear_velocity, angular_velocity):
    odom.header = Header()
    odom.header.stamp = sensor_stamp()
    odom.header.frame_id = 'world'
    odom.child_frame_id = 'roboracer_1'
    odom.pose.pose.position.x = position[0]
    odom.pose.pose.position.y = position[1]
    odom.pose.pose.position.z = position[2]
    odom.pose.pose.orientation.x = orientation_quaternion[0]
    odom.pose.pose.orientation.y = orientation_quaternion[1]
    odom.pose.pose.orientation.z = orientation_quaternion[2]
    odom.pose.pose.orientation.w = orientation_quaternion[3]
    odom.pose.covariance = [0.0025, 0.0, 0.0, 0.0, 0.0, 0.0,
                            0.0, 0.0025, 0.0, 0.0, 0.0, 0.0,
                            0.0, 0.0, 0.0025, 0.0, 0.0, 0.0,
                            0.0, 0.0, 0.0, 0.0025, 0.0, 0.0,
                            0.0, 0.0, 0.0, 0.0, 0.0025, 0.0,
                            0.0, 0.0, 0.0, 0.0, 0.0, 0.0025]
    odom.twist.twist.linear.x = linear_velocity[0]
    odom.twist.twist.linear.y = linear_velocity[1]
    odom.twist.twist.linear.z = linear_velocity[2]
    odom.twist.twist.angular.x = angular_velocity[0]
    odom.twist.twist.angular.y = angular_velocity[1]
    odom.twist.twist.angular.z = angular_velocity[2]
    odom.twist.covariance = [0.0025, 0.0, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0025, 0.0, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0025, 0.0, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0025, 0.0, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0025, 0.0,
                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0025]
    return odom

def create_laserscan_msg(ls, lidar_scan_rate, lidar_range_array, lidar_intensity_array):
    ls.header = Header()
    ls.header.stamp = sensor_stamp()
    ls.header.frame_id = 'lidar'
    ls.angle_min = -2.35619 # Minimum angle of laser scan (0 degrees)
    ls.angle_max = 2.35619 # Maximum angle of laser scan (270 degrees)
    ls.angle_increment = 0.004363323 # Angular resolution of laser scan (0.25 degree)
    ls.time_increment = (1/lidar_scan_rate)/1080 # Time required to scan 1 degree
    ls.scan_time = 1/lidar_scan_rate # Time required to complete a scan
    ls.range_min = 0.06 # Minimum sensor range (in meters)
    ls.range_max = 10.0 # Maximum sensor range (in meters)
    ls.ranges = lidar_range_array
    ls.intensities = lidar_intensity_array
    return ls

def create_image_msg(img, frame_id):
    img = cv_bridge.cv2_to_imgmsg(img, encoding="rgb8")
    img.header = Header()
    img.header.stamp = sensor_stamp()
    img.header.frame_id = frame_id
    return img

def create_tf_msg(child_frame_id, parent_frame_id, position_tf, orientation_tf):
    tf = TransformStamped()
    tf.header.stamp = sensor_stamp()
    tf.header.frame_id = parent_frame_id
    tf.child_frame_id = child_frame_id
    tf.transform.translation.x = position_tf[0] # Pos X
    tf.transform.translation.y = position_tf[1] # Pos Y
    tf.transform.translation.z = position_tf[2] # Pos Z
    tf.transform.rotation.x = orientation_tf[0] # Quat X
    tf.transform.rotation.y = orientation_tf[1] # Quat Y
    tf.transform.rotation.z = orientation_tf[2] # Quat Z
    tf.transform.rotation.w = orientation_tf[3] # Quat W
    return tf

def broadcast_transforms(tf_broadcaster, autodrive):
    tf_list = []
    if autodrive_bridge.get_parameter('publish_world_tf').value:
        tf_list.append(create_tf_msg("roboracer_1", "world", autodrive.position, autodrive.orientation_quaternion))
    if not autodrive_bridge.get_parameter('publish_wheel_tf').value:
        if tf_list:
            tf_broadcaster.sendTransform(tf_list)
        return
    tf_list.append(create_tf_msg("left_encoder", "roboracer_1", np.asarray([0.0, 0.12, 0.0]), quaternion_from_euler(0.0, 120*autodrive.encoder_angles[0]%6.283, 0.0)))
    tf_list.append(create_tf_msg("right_encoder", "roboracer_1", np.asarray([0.0, -0.12, 0.0]), quaternion_from_euler(0.0, 120*autodrive.encoder_angles[1]%6.283, 0.0)))
    tf_list.append(create_tf_msg("front_left_wheel", "roboracer_1", np.asarray([0.33, 0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(autodrive.steering))/(2*0.141537-2*0.0765*np.tan(autodrive.steering))))))
    tf_list.append(create_tf_msg("front_right_wheel", "roboracer_1", np.asarray([0.33, -0.118, 0.0]), quaternion_from_euler(0.0, 0.0, np.arctan((2*0.141537*np.tan(autodrive.steering))/(2*0.141537+2*0.0765*np.tan(autodrive.steering))))))
    tf_list.append(create_tf_msg("rear_left_wheel", "roboracer_1", np.asarray([0.0, 0.118, 0.0]), quaternion_from_euler(0.0, autodrive.encoder_angles[0]%6.283, 0.0)))
    tf_list.append(create_tf_msg("rear_right_wheel", "roboracer_1", np.asarray([0.0, -0.118, 0.0]), quaternion_from_euler(0.0, autodrive.encoder_angles[1]%6.283, 0.0)))
    tf_broadcaster.sendTransform(tf_list)

#########################################################
# ROS 2 MESSAGE DEFINITIONS
#########################################################

msg_int32 = Int32()
msg_float32 = Float32()
msg_jointstate = JointState()
msg_point = Point()
msg_imu = Imu()
msg_odom = Odometry()
msg_laserscan = LaserScan()
msg_transform = TransformStamped()

#########################################################
# ROS 2 PUBLISHER FUNCTIONS
#########################################################

# VEHICLE DATA PUBLISHER FUNCTIONS

def publish_actuator_feedbacks(throttle, steering):
    publishers['pub_throttle'].publish(create_float_msg(msg_float32, throttle))
    publishers['pub_steering'].publish(create_float_msg(msg_float32, steering))
    publishers['pub_steering_state'].publish(create_joint_state_msg(
        msg_jointstate, steering, 'steering', 'roboracer_1'))

def publish_encoder_data(encoder_angles):
    publishers['pub_left_encoder'].publish(create_joint_state_msg(msg_jointstate, encoder_angles[0], "left_encoder", "left_encoder"))
    publishers['pub_right_encoder'].publish(create_joint_state_msg(msg_jointstate, encoder_angles[1], "right_encoder", "right_encoder"))

def publish_ips_data(position):
    publishers['pub_ips'].publish(create_point_msg(msg_point, position))

def publish_imu_data(orientation_quaternion, angular_velocity, linear_acceleration):
    publishers['pub_imu'].publish(create_imu_msg(msg_imu, orientation_quaternion, angular_velocity, linear_acceleration))

def publish_odometery_data(position, orientation_quaternion, linear_velocity, angular_velocity):
    publishers['pub_odometer'].publish(create_odom_msg(msg_odom, position, orientation_quaternion, linear_velocity, angular_velocity))

def publish_lidar_scan(lidar_scan_rate, lidar_range_array, lidar_intensity_array):
    publishers['pub_lidar'].publish(create_laserscan_msg(msg_laserscan, lidar_scan_rate, lidar_range_array.tolist(), lidar_intensity_array.tolist()))

def publish_camera_images(front_camera_image):
    publishers['pub_front_camera'].publish(create_image_msg(front_camera_image, "front_camera"))

def publish_lap_count_data(lap_count):
    publishers['pub_lap_count'].publish(create_int_msg(msg_int32, lap_count))

def publish_lap_time_data(lap_time):
    publishers['pub_lap_time'].publish(create_float_msg(msg_float32, lap_time))

def publish_last_lap_time_data(last_lap_time):
    publishers['pub_last_lap_time'].publish(create_float_msg(msg_float32, last_lap_time))

def publish_best_lap_time_data(best_lap_time):
    publishers['pub_best_lap_time'].publish(create_float_msg(msg_float32, best_lap_time))

def publish_collision_count_data(collision_count):
    publishers['pub_collision_count'].publish(create_int_msg(msg_int32, collision_count))

#########################################################
# ROS 2 SUBSCRIBER CALLBACKS
#########################################################

# VEHICLE DATA SUBSCRIBER CALLBACKS

def callback_reset_command(reset_command_msg):
    global autodrive
    autodrive.reset_command = reset_command_msg.data

#########################################################
# WEBSOCKET SERVER INFRASTRUCTURE
#########################################################

# Initialize the server
sio = socketio.Server(async_mode='gevent')

# Registering "connect" event handler for the server
@sio.on('connect')
def connect(sid, environ):
    if command_safety is not None:
        command_safety.invalidate('simulator connected; waiting for fresh pair')
    print("Connected!")


@sio.on('disconnect')
def disconnect(sid):
    if command_safety is not None:
        command_safety.invalidate('simulator disconnected')

# Registering "Bridge" event handler for the server
@sio.on('Bridge')
def bridge(sid, data):
    # Global declarations
    global autodrive, autodrive_bridge, cv_bridge, publishers, transform_broadcaster

    # Wait for data to become available
    if data:
        try:
            fresh = prepare_packet_clock(data)
        except ValueError as exc:
            # Discard one inconsistent packet. The wall-time command lease and
            # sensor watchdogs still expire if trustworthy telemetry does not resume.
            autodrive_bridge.get_logger().warning(
                'Discarding packet with invalid simulator time: '+str(exc), throttle_duration_sec=1.)
            send_commands()
            return
        if not fresh:
            send_commands()
            return
        ########################################################################
        # INCOMMING DATA
        ########################################################################
        # Actuator feedbacks
        autodrive.throttle = float(data["V1 Throttle"])
        autodrive.steering = float(data["V1 Steering"])
        # Wheel encoders
        autodrive.encoder_angles = np.fromstring(data["V1 Encoder Angles"], dtype=float, sep=' ')
        # IPS
        autodrive.position = np.fromstring(data["V1 Position"], dtype=float, sep=' ')
        # IMU
        autodrive.orientation_quaternion = np.fromstring(data["V1 Orientation Quaternion"], dtype=float, sep=' ')
        autodrive.angular_velocity = np.fromstring(data["V1 Angular Velocity"], dtype=float, sep=' ')
        autodrive.linear_acceleration = np.fromstring(data["V1 Linear Acceleration"], dtype=float, sep=' ')
        # Speedometer
        autodrive.linear_velocity = np.fromstring(data["V1 Linear Velocity"], dtype=float, sep=' ')
        # LIDAR
        autodrive.lidar_scan_rate = float(data["V1 LIDAR Scan Rate"])
        autodrive.lidar_range_array = np.fromstring(gzip.decompress(base64.b64decode(data["V1 LIDAR Range Array"])).decode('utf-8'), sep='\n')
        # Cameras
        camera_enabled = autodrive_bridge.get_parameter('publish_camera_images').value
        if camera_enabled:
            autodrive.front_camera_image = np.asarray(Image.open(BytesIO(base64.b64decode(data["V1 Front Camera Image"]))))
        # Lap data
        autodrive.lap_count = int(float(data["V1 Lap Count"]))
        autodrive.lap_time = float(data["V1 Lap Time"])
        autodrive.last_lap_time = float(data["V1 Last Lap Time"])
        autodrive.best_lap_time = float(data["V1 Best Lap Time"])
        autodrive.collision_count = int(float(data["V1 Collisions"]))

        # Actuator feedbacks
        publish_actuator_feedbacks(autodrive.throttle, autodrive.steering)
        # Wheel encoders
        publish_encoder_data(autodrive.encoder_angles)
        # IPS
        publish_ips_data(autodrive.position)
        # IMU
        publish_imu_data(autodrive.orientation_quaternion, autodrive.angular_velocity, autodrive.linear_acceleration)
        # Odometry
        publish_odometery_data(autodrive.position, autodrive.orientation_quaternion, autodrive.linear_velocity, autodrive.angular_velocity)
        # Coordinate transforms
        broadcast_transforms(transform_broadcaster, autodrive)
        # LIDAR
        publish_lidar_scan(autodrive.lidar_scan_rate, autodrive.lidar_range_array, autodrive.lidar_intensity_array)
        # Cameras
        if camera_enabled:
            publish_camera_images(autodrive.front_camera_image)
        # Lap data
        publish_lap_count_data(autodrive.lap_count)
        publish_lap_time_data(autodrive.lap_time)
        publish_last_lap_time_data(autodrive.last_lap_time)
        publish_best_lap_time_data(autodrive.best_lap_time)
        publish_collision_count_data(autodrive.collision_count)
        stamp = sensor_stamp()
        publishers['pub_lap_state'].publish(String(data=json.dumps(lap_state(
            stamp.sec+stamp.nanosec*1e-9, simulator_time.epoch,
            autodrive.lap_count, autodrive.last_lap_time, autodrive.collision_count))))

        ########################################################################
        # OUTGOING DATA
        ########################################################################
        # Vehicle and simulation commands
        send_commands()

#########################################################
# AUTODRIVE ROS 2 BRIDGE INFRASTRUCTURE
#########################################################

# def timer_callback():
#     global autodrive
#     # Actuator feedbacks
#     publish_actuator_feedbacks(autodrive.throttle, autodrive.steering)
#     # Wheel encoders
#     publish_encoder_data(autodrive.encoder_angles)
#     # IPS
#     publish_ips_data(autodrive.position)
#     # IMU
#     publish_imu_data(autodrive.orientation_quaternion, autodrive.angular_velocity, autodrive.linear_acceleration)
#     # Odometry
#     publish_odometery_data(autodrive.position, autodrive.orientation_quaternion, autodrive.linear_velocity, autodrive.angular_velocity)
#     # Coordinate transforms
#     broadcast_transforms(transform_broadcaster, autodrive)
#     # LIDAR
#     publish_lidar_scan(autodrive.lidar_scan_rate, autodrive.lidar_range_array, autodrive.lidar_intensity_array)
#     # Cameras
#     publish_camera_images(autodrive.front_camera_image)
#     # Lap data
#     publish_lap_count_data(autodrive.lap_count)
#     publish_lap_time_data(autodrive.lap_time)
#     publish_last_lap_time_data(autodrive.last_lap_time)
#     publish_best_lap_time_data(autodrive.best_lap_time)
#     publish_collision_count_data(autodrive.collision_count)

def main():
    # Global declarations
    global autodrive, autodrive_bridge, cv_bridge, publishers, transform_broadcaster
    global command_safety, clock_publisher

    # ROS 2 infrastructure
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    autodrive_bridge = rclpy.create_node('autodrive_bridge') # Create ROS 2 node
    autodrive_bridge.declare_parameter('publish_world_tf', True)
    autodrive_bridge.declare_parameter('publish_wheel_tf', True)
    autodrive_bridge.declare_parameter('publish_camera_images', True)
    autodrive_bridge.declare_parameter('use_simulator_clock', False)
    clock_publisher = autodrive_bridge.create_publisher(Clock, '/clock', 1)
    command_safety = CommandSafetyAdapter(autodrive_bridge)
    qos_profile = QoSProfile( # Ouality of Service profile
        durability=QoSDurabilityPolicy.VOLATILE, # Volatile durability with no attempt made to persist samples
        reliability=QoSReliabilityPolicy.RELIABLE, # Reliable (not best effort) communication to guarantee that samples are delivered
        history=QoSHistoryPolicy.KEEP_LAST, # Keep/store only up to last N samples
        depth=1 # Queue (buffer) size/depth (only honored if the “history” policy was set to “keep last”)
        )
    cv_bridge = CvBridge() # ROS bridge object for OpenCV library to handle image data
    transform_broadcaster = tf2_ros.TransformBroadcaster(autodrive_bridge) # Initialize transform broadcaster
    # Rigid mounts are valid at every acquisition time. Publishing these dynamically
    # just before a scan otherwise forces unnecessary future-TF waits for that scan.
    static_broadcaster = tf2_ros.StaticTransformBroadcaster(autodrive_bridge)
    static_broadcaster.sendTransform([
        create_tf_msg('ips', 'roboracer_1', [0.08, 0.0, 0.055], [0., 0., 0., 1.]),
        create_tf_msg('imu', 'roboracer_1', [0.08, 0.0, 0.055], [0., 0., 0., 1.]),
        create_tf_msg('lidar', 'roboracer_1', [0.2733, 0.0, 0.096], [0., 0., 0., 1.]),
        create_tf_msg('front_camera', 'roboracer_1',
                      [-0.015, 0.0, 0.15], [0., 0.0871557, 0., 0.9961947]),
    ])
    publishers = {e.name: autodrive_bridge.create_publisher(e.type, e.topic, qos_profile)
                  for e in config.pub_sub_dict.publishers} # Publishers
    publishers['pub_lap_state'] = autodrive_bridge.create_publisher(
        String, '/autodrive/roboracer_1/lap_state', 1)
    callbacks = {
        '/autodrive/roboracer_1/throttle_command': command_safety.throttle,
        '/autodrive/roboracer_1/steering_command': command_safety.steering,
        '/autodrive/reset_command': callback_reset_command
    } # Subscriber callback functions
    [autodrive_bridge.create_subscription(e.type, e.topic, callbacks[e.topic], qos_profile) for e in config.pub_sub_dict.subscribers] # Subscribers

    # timer_period = 0.025 # Timer period in seconds
    # autodrive_bridge.create_timer(timer_period, timer_callback)

    # If num_threads is not specified then num_threads will be multiprocessing.cpu_count() if it is implemented
    # Otherwise it will use a single thread
    executor = CommandSafetyExecutor(command_safety)
    executor.add_node(autodrive_bridge) # Add node whose callbacks should be managed by this executor

    process = Thread(target=executor.spin, daemon=True) # Runs callbacks in the thread
    process.start() # Activate the thread as a demon (background process) and prompt it to the target function (spin the executor)

    app = socketio.WSGIApp(sio) # Create socketio WSGI application
    server = pywsgi.WSGIServer(('', 4567), app, handler_class=WebSocketHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        command_safety.invalidate('bridge shutdown')
        sio.emit('Bridge', data={'V1 Throttle': '0.0', 'V1 Steering': '0.0', 'V1 Reset': 'False'})
        server.stop(timeout=1)
        executor.shutdown(timeout_sec=1)
        autodrive_bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

################################################################################

if __name__ == '__main__':
    main() # Call main function of AutoDRIVE ROS 2 bridge
