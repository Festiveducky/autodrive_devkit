#!/usr/bin/env bash
# Replace only the explicitly identified NMPC process, preserving localization.
# Usage: bash restart_racing_controller.sh PID CONFIG OUTPUT MAP_PREFIX PATH_NPZ
set -eo pipefail
if [[ $# != 5 ]]; then
  echo "Usage: $0 PID CONFIG OUTPUT MAP_PREFIX PATH_NPZ" >&2
  exit 2
fi
pid=$1
config=$2
output=$3
map_prefix=$4
path_file=$5
source /opt/ros/humble/setup.bash
source "${RACING_SETUP:-/tmp/mapping_ws/install/setup.bash}"
set -u
entry="$(ros2 pkg prefix autodrive_roboracer)/lib/autodrive_roboracer/nmpc_tracker_node"
[[ -f "$config" && -f "$map_prefix.yaml" && -f "$path_file" && -x "$entry" ]]
python3 - "$pid" "$entry" <<'PY'
import pathlib, sys
pid, entry = sys.argv[1:]
if not pid.isdecimal():
    raise SystemExit('PID must be an explicit integer')
proc = pathlib.Path('/proc', pid)
if not proc.exists() or proc.joinpath('stat').read_text().split(')')[-1].split()[0] == 'Z':
    raise SystemExit(0)
args = proc.joinpath('cmdline').read_bytes().split(b'\0')
if len(args) < 2 or args[1].decode() != entry:
    raise SystemExit('PID does not belong to the installed NMPC entry point')
PY
active() {
  kill -0 "$pid" 2>/dev/null && [[ "$(ps -p "$pid" -o stat=)" != Z* ]]
}
if active; then
  timeout 5 ros2 service call /nmpc/enable std_srvs/srv/SetBool '{data: false}'
  kill -TERM "$pid"
fi
for _ in {1..200}; do
  if ! active; then break; fi
  sleep .05
done
if active; then
  echo "Old NMPC process has not exited; refusing to create a second owner" >&2
  exit 1
fi
mkdir -p "$output"
cp "$config" "$output/controller_config.yaml"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
nohup "$entry" --ros-args --params-file "$output/controller_config.yaml" \
  -p "map_file:=$map_prefix.yaml" -p "path_file:=$path_file" \
  -p "output_dir:=$output" > "$output/controller.log" 2>&1 < /dev/null &
printf '%s\n' "$!" > "$output/controller.pid"
printf '%s\n' "$output" > /tmp/racing_controller_dir
echo "Controller PID $!, disabled; logs in $output"
