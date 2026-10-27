#!/usr/bin/env bash
# One invocation after the documented build; keep the fixed SLAM overlay first.
set -eo pipefail
source /opt/ros/humble/setup.bash
source "${RACING_SETUP:-/tmp/mapping_ws/install/setup.bash}"
slam_setup="${SLAM_EDGE_SETUP:-/tmp/slam_edge_ws/install/local_setup.bash}"
if [[ ! -f "$slam_setup" ]]; then
  echo 'Missing patched SLAM overlay; follow SIMULATOR_RUNBOOK.md raster-edge build.' >&2
  exit 1
fi
source "$slam_setup"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec ros2 launch autodrive_roboracer map_and_race.launch.py "$@"
