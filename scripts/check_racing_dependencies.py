"""Probe only the racing container's required libraries; no ROS nodes are created."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET


missing = []
for package in ('slam_toolbox', 'robot_localization', 'nav2_map_server'):
    if not (Path('/opt/ros/humble/share')/package/'package.xml').exists():
        missing.append(package)
for module in ('numpy', 'scipy', 'skimage', 'matplotlib', 'yaml', 'PIL', 'osqp', 'casadi'):
    if importlib.util.find_spec(module) is None:
        missing.append(module)
tf = Path('/opt/ros/humble/share/tf2_ros/package.xml')
if not tf.exists() or tuple(map(int, ET.parse(tf).findtext('version').split('.'))) < (0, 25, 24):
    missing.append('tf2_ros >= 0.25.24')
if missing:
    print('Missing racing dependencies: '+', '.join(missing))
    raise SystemExit(1)
print('Racing dependencies ready.')
