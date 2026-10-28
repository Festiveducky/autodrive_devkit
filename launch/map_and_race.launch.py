"""One command for a fresh track: map, plan, localize and progressively race."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('autodrive_roboracer'))
    defaults = {
        'output_dir': '/home/autodrive_devkit/src/autodrive_devkit/diagnostics/session_' +
                      datetime.now().strftime('%Y%m%dT%H%M%S'),
        'calibration_file': str(share/'config/encoder_calibration.json'),
        'meters_per_encoder_unit': '0.0',
        'racing_config': str(share/'config/racing_combined.yaml'),
        'mapping_speed': '1.5', 'initial_pace': '2.0', 'maximum_pace': '12.0',
        'pace_mode': 'full',
        'race_laps': '3', 'mapping_timeout': '300.0', 'planning_timeout': '240.0',
        'track_id': 'new_track', 'auto_save_best': 'true',
        'preset_library': '/home/autodrive_devkit/src/autodrive_devkit/saved_profiles',
    }
    parameters = {key: ParameterValue(LaunchConfiguration(key), value_type=(
        bool if key == 'auto_save_best' else int if key == 'race_laps' else float if key in (
            'mapping_speed', 'initial_pace', 'maximum_pace', 'mapping_timeout',
            'planning_timeout', 'meters_per_encoder_unit') else str)) for key in defaults}
    return LaunchDescription([
        *[SetEnvironmentVariable(key, '1') for key in (
            'OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')],
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        Node(package='autodrive_roboracer', executable='race_session_node',
             name='race_session', output='screen', parameters=[parameters]),
    ])
