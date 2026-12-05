from setuptools import setup
import os
from glob import glob

package_name = 'autodrive_roboracer'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')), # Launch files
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')), # RViz configuration files
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Chinmay Vilas Samak' 'Tanmay Vilas Samak',
    maintainer_email='csamak@clemson.edu' 'tsamak@clemson.edu',
    description='AutoDRIVE Ecosystem ROS 2 Package for RoboRacer',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'autodrive_bridge = autodrive_roboracer.autodrive_bridge:main', # AutoDRIVE ROS 2 bridge
            'teleop_keyboard = autodrive_roboracer.teleop_keyboard:main', # Teleoperation with keyboard
            'wall_follow_node = autodrive_roboracer.wall_follow_node:main',
            'legacy_gap_node = autodrive_roboracer.legacy_gap_node:main',
            'sensor_diagnostics_node = autodrive_roboracer.sensor_diagnostics_node:main',
            'local_odometry_node = autodrive_roboracer.local_odometry_node:main',
            'mapping_controller_node = autodrive_roboracer.mapping_controller_node:main',
            'mapping_session_node = autodrive_roboracer.mapping_session_node:main',
            'plan_track = autodrive_roboracer.track_planning:main',
            'plan_lap_time = autodrive_roboracer.lap_time_planning:main',
            'nmpc_tracker_node = autodrive_roboracer.nmpc_tracker_node:main',
            'map_localization_node = autodrive_roboracer.map_localization_node:main',
            'acceleration_calibration = autodrive_roboracer.calibration_session:main',
            'race_session_node = autodrive_roboracer.race_session_node:main',
        ],
    },
)
