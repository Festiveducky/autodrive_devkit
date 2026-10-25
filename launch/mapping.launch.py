"""Complete sensor-only mapping or saved-graph localization stack."""

import os
import ast
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    """Validate mode and saved graph before opening the bridge."""
    share = get_package_share_directory('autodrive_roboracer')
    mode = LaunchConfiguration('mode').perform(context)
    root = LaunchConfiguration('output_dir').perform(context)
    prefix = LaunchConfiguration('map_file').perform(context)
    enabled = LaunchConfiguration('enabled').perform(context).lower() == 'true'
    controller = LaunchConfiguration('controller').perform(context)
    if controller not in ('mapping', 'nmpc'):
        raise ValueError('controller must be mapping or nmpc')
    if controller == 'nmpc' and mode != 'localization':
        raise ValueError('NMPC requires saved-map localization')
    controller_overrides = {'output_dir': root, 'enabled': enabled}
    speed_override = LaunchConfiguration('target_speed').perform(context)
    if speed_override:
        controller_overrides['target_speed'] = float(speed_override)
    if mode not in ('mapping', 'localization'):
        raise ValueError('mode must be mapping or localization')
    if mode == 'localization' and not all(Path(prefix + suffix).is_file()
                                          for suffix in ('.posegraph', '.data')):
        raise ValueError('localization requires an existing .posegraph and .data prefix')
    slam_parameters = [os.path.join(share, 'config', 'slam_mapping.yaml'), {'mode': mode}]
    if mode == 'localization':
        initial = ast.literal_eval(LaunchConfiguration('initial_pose').perform(context))
        if (not isinstance(initial, (list, tuple)) or len(initial) != 3
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in initial)):
            raise ValueError('initial_pose must be finite [map_x, map_y, yaw_radians]')
        # Humble localization rejects START_AT_FIRST_NODE; use the mapping-origin pose.
        slam_parameters.append({'map_file_name': prefix, 'map_start_at_dock': False,
                                'map_start_pose': [float(v) for v in initial]})
    if controller == 'mapping':
        driver = Node(package='autodrive_roboracer', executable='mapping_controller_node',
                      name='mapping_controller', output='screen', parameters=[
                          os.path.join(share, 'config', 'mapping_controller.yaml'), controller_overrides])
    else:
        path_file = LaunchConfiguration('path_file').perform(context)
        if not Path(path_file).is_file():
            raise ValueError('NMPC requires the validated path.npz file')
        overrides = {'output_dir': root, 'map_file': prefix+'.yaml', 'path_file': path_file}
        if speed_override:
            overrides['pace'] = float(speed_override)
        driver = Node(package='autodrive_roboracer', executable='nmpc_tracker_node',
                      name='nmpc_tracker', output='screen', parameters=[
                          os.path.join(share, 'config', 'nmpc.yaml'), overrides])
    return [
        Node(package='autodrive_roboracer', executable='autodrive_bridge',
             name='autodrive_bridge', output='screen', parameters=[{
                 'publish_world_tf': False,
                 'command_owner': '/mapping_controller' if controller == 'mapping' else '/nmpc_tracker'}]),
        Node(package='autodrive_roboracer', executable='local_odometry_node',
             name='local_odometry_node', output='screen', parameters=[{'output_dir': root}]),
        Node(package='robot_localization', executable='ekf_node', name='local_odometry_ekf',
             output='screen', parameters=[os.path.join(share, 'config', 'local_odometry_ekf.yaml')],
             remappings=[('odometry/filtered', '/local_odometry/filtered'),
                         ('set_pose', '/local_odometry/set_pose')]),
        Node(package='slam_toolbox', executable=(
            'async_slam_toolbox_node' if mode == 'mapping' else 'localization_slam_toolbox_node'),
             name='slam_toolbox', output='screen', parameters=slam_parameters),
        Node(package='autodrive_roboracer', executable='mapping_session_node',
             name='mapping_session', output='screen', parameters=[{
                 'output_dir': root, 'mode': mode}]),
        driver,
    ]


def generate_launch_description():
    return LaunchDescription([
        # Tiny ICP matrices become slower and contend with ROS when BLAS spawns a pool.
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('enabled', default_value='false'),
        DeclareLaunchArgument('target_speed', default_value=''),
        DeclareLaunchArgument('controller', default_value='mapping'),
        DeclareLaunchArgument('path_file', default_value=''),
        DeclareLaunchArgument('map_file', default_value=''),
        DeclareLaunchArgument('initial_pose', default_value='[0.0,0.0,0.0]'),
        DeclareLaunchArgument('output_dir', default_value=(
            '/home/autodrive_devkit/src/autodrive_devkit/diagnostics/mapping')),
        OpaqueFunction(function=start),
    ])
