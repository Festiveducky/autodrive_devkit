"""Construct the replay supervisor without launching any driving processes."""
import importlib.util
import json
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.skipif(not importlib.util.find_spec('rclpy'), reason='ROS required')


@pytest.mark.parametrize('node_name,strategy,generator,expected', [
    ('nmpc_tracker', 'original', 'minimum_time', 'minimum_time'),
    ('race_driver', 'straight_sprint', 'original', 'straight_sprint'),
    ('race_driver', 'minimum_time', 'original', 'minimum_time'),
    ('race_driver', None, 'original', None),
])
def test_constructor_accepts_saved_node_name_and_retains_saved_strategy(
        tmp_path, node_name, strategy, generator, expected):
    import rclpy
    from autodrive_roboracer.race_session_node import RaceSession
    params = dict(maximum_speed=5.)
    if strategy is not None:
        params['speed_profile_strategy'] = strategy
    config = tmp_path/'controller.yaml'
    config.write_text(yaml.safe_dump({node_name: dict(ros__parameters=params)}))
    rclpy.init(args=['--ros-args', '-p', 'output_dir:='+str(tmp_path/'output'),
                     '-p', 'racing_config:='+str(config), '-p', 'path_generator:='+generator])
    node = None
    try:
        node = RaceSession()
        assert node.children == {}
        effective = yaml.safe_load(Path(node.options['racing_config']).read_text())
        assert effective[node_name]['ros__parameters'].get('speed_profile_strategy') == expected
        assert yaml.safe_load(config.read_text())[node_name]['ros__parameters'] == params
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.shutdown()
