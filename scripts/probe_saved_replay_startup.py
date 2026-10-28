"""Check one frozen supervisor and envelope without starting child processes."""
import json
from pathlib import Path
import sys

root = Path(sys.argv[1]).resolve()
output = Path(sys.argv[2]).resolve()
sys.path.insert(0, str(root/'runtime'))
import rclpy
import yaml
from autodrive_roboracer.race_session_node import RaceSession
from autodrive_roboracer.race_presets import verify
from autodrive_roboracer.preset_replay import validate_envelope

assert verify(root) > 0
rclpy.init(args=['--ros-args', '-p', 'output_dir:='+str(output), '-p',
                 'racing_config:='+str(root/'controller.yaml')])
node = None
try:
    node = RaceSession()
    assert node.children == {}
    expected = yaml.safe_load((root/'controller.yaml').read_text())
    effective = yaml.safe_load(Path(node.options['racing_config']).read_text())
    assert expected == effective
    validate_envelope(root, json.loads((root/'manifest.json').read_text()))
    print(root.name+': constructor, archived controller, exact envelope and checksums PASS; no children started')
finally:
    if node is not None:
        node.close()
        node.destroy_node()
    rclpy.shutdown()
