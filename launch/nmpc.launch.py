"""Saved-map localization and exclusive NMPC actuator ownership; starts disabled."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    source = os.path.join(get_package_share_directory('autodrive_roboracer'),
                          'launch', 'mapping.launch.py')
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(source),
        launch_arguments={'controller': 'nmpc', 'mode': 'localization'}.items())])
