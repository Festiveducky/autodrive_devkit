#!/usr/bin/env bash
# Host GUI/console entry. No shell text is assembled from user input.
set -eo pipefail
base=/home/autodrive_devkit/src/autodrive_devkit
source /opt/ros/humble/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
if [[ "$1" == stop || "$1" == status || "$1" == list ]]; then
  export PYTHONPATH="$base:$PYTHONPATH"
  exec python3 -m autodrive_roboracer.racing_manager "$@"
fi
if [[ "$1" == build ]]; then
  export PYTHONPATH="$base:$PYTHONPATH"
  python3 -c 'from autodrive_roboracer.racing_manager import active; assert not active(), "Stop the active run before building"'
  if ! python3 "$base/scripts/check_racing_dependencies.py"; then
    echo 'Installing missing racing libraries inside this task container (first setup).'
    apt-get update
    DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      ros-humble-robot-localization ros-humble-slam-toolbox ros-humble-nav2-map-server \
      ros-humble-tf2-ros ros-humble-tf2-ros-py ros-humble-tf2-sensor-msgs \
      ros-humble-tf2-geometry-msgs python3-scipy python3-skimage python3-matplotlib \
      python3-yaml python3-pil python3-joblib libceres-dev liblapack-dev \
      libsuitesparse-dev libtbb-dev qtbase5-dev
    # Preserve the ROS image's NumPy/SciPy ABI rather than upgrading dependencies.
    python3 -m pip install --no-deps osqp==1.1.3 casadi==3.8.1
    python3 "$base/scripts/check_racing_dependencies.py"
  fi
  # A crashed launcher cannot hold the lock once its recorded process has exited.
  if [[ -d "$base/diagnostics/launcher_state.lock" ]]; then
    rmdir "$base/diagnostics/launcher_state.lock"
  fi
  mkdir -p /tmp/mapping_ws/src/autodrive_devkit
  cd "$base"
  tar --exclude=./diagnostics --exclude=./saved_profiles --exclude=./saved_maps --exclude=./generated_paths --exclude=./.git --exclude=__pycache__ -cf - . |
    tar --warning=no-timestamp -C /tmp/mapping_ws/src/autodrive_devkit -xf -
  cd /tmp/mapping_ws
  colcon build --packages-select autodrive_roboracer --executor sequential
  exit
fi
source /tmp/mapping_ws/install/setup.bash
if [[ "$1" == map ]]; then
  if [[ ! -f /tmp/slam_edge_ws/install/local_setup.bash ]]; then
    echo 'Building the pinned raster-edge SLAM fix (first launch only).'
    echo '1a69a6db1473e4c2cabe34e3fd38186fcde3f5bacf00e5e9fcfa0b6b43263303  /tmp/slam-toolbox-2.6.10.tar.gz' | sha256sum -c -
    mkdir -p /tmp/slam_edge_ws/src/slam_toolbox
    tar -xzf /tmp/slam-toolbox-2.6.10.tar.gz --strip-components=1 -C /tmp/slam_edge_ws/src/slam_toolbox
    python3 "$base/scripts/patch_karto_bounds.py" /tmp/slam_edge_ws/src/slam_toolbox
    (cd /tmp/slam_edge_ws && colcon build --packages-select slam_toolbox --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release)
  fi
  source /tmp/slam_edge_ws/install/local_setup.bash
fi
exec python3 -m autodrive_roboracer.racing_manager "$@"
