#!/usr/bin/env bash
set -eo pipefail
snapshot="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "${RACING_SETUP:-/tmp/mapping_ws/install/setup.bash}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$snapshot/runtime:$PYTHONPATH"
exec python3 "$snapshot/replay.py" "$@"
