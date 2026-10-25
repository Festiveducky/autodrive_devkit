"""Launch sensor-only local odometry; the EKF exclusively owns odom -> rear axle."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the bridge without ground-truth TF, sensor adapter, and planar EKF."""
    config = os.path.join(get_package_share_directory('autodrive_roboracer'),
                          'config', 'local_odometry_ekf.yaml')
    return LaunchDescription([
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        DeclareLaunchArgument('output_dir', default_value=(
            '/home/autodrive_devkit/src/autodrive_devkit/diagnostics/local_odometry')),
        DeclareLaunchArgument('meters_per_encoder_unit', default_value='0.0'),
        Node(package='autodrive_roboracer', executable='autodrive_bridge',
             name='autodrive_bridge', output='screen',
             parameters=[{'publish_world_tf': False}]),
        Node(package='autodrive_roboracer', executable='local_odometry_node',
             name='local_odometry_node', output='screen', parameters=[{
                 'output_dir': ParameterValue(LaunchConfiguration('output_dir'), value_type=str),
                 'meters_per_encoder_unit': ParameterValue(
                     LaunchConfiguration('meters_per_encoder_unit'), value_type=float),
             }]),
        Node(package='robot_localization', executable='ekf_node', name='local_odometry_ekf',
             output='screen', parameters=[config], remappings=[
                 ('odometry/filtered', '/local_odometry/filtered'),
                 ('set_pose', '/local_odometry/set_pose'),
             ]),
    ])
