# Simulator and diagnostics runbook

## Simple launcher and saved bests (2026-10-27)

From the repository root on Windows:

```powershell
python autodrive_devkit/racing_gui.py
```

Standard-library Tkinter; no host ROS installation. Requires Docker Desktop and
existing `penn-challenge` image. Starts Docker/task container, builds the package,
sources ROS and starts the bridge. First-time mapping setup downloads the pinned,
checksum-verified SLAM source and builds the documented raster-edge fix. Missing
ROS/numerical dependencies are installed inside the task container; first setup
needs internet and may take several minutes. Existing-container setup/build is
verified; a full clean-container network installation has not been repeated.

- **Map and race**: choose a unique track name; reset Unity, select Autonomous,
  click the button, and press Connect when the bridge listens. Mapping, stationary
  save/planning, then **three racing laps by default**, with no reset between phases.
  Full grip/acceleration/steering-limited pace is selected before racing; off-line
  path acquisition stays slow until aligned.
- **Run saved**: select the same Unity track and matching record, reset to its
  original start, select Autonomous, click Run saved, then Connect. Three laps;
  no remapping or path optimization.
- **Stop**: path-following coast, then shutdown of owned processes. Closing during
  a run requests Stop; close again after shutdown. Refresh reloads saved records.

Track labels are user-selected identities, not automatic track recognition. Use a
**new name when changing tracks**. `track_2` is the current bridge/raised-area track;
`track_1` is the earlier short track. Saved replay assumes the original reset pose.

| Track | Preset | Recorded Unity best | Provenance |
|---|---|---:|---|
| track_2 | `13p26s_20261027` | **13.2596998215 s** | Exact executed driving runtime; three route circuits, zero collisions |
| track_1 | `track1_7p3007_historical` | 7.3007001877 s | Historical fastest map/path/settings; current compatibility runtime |
| track_1 | `track1_7p4266_stable` | 7.4266 s | Later stable conversion; historical eight crossings, zero collisions |

The short-track original executable was not archived. Its fastest run used evolving
encoder calibration; current compatibility replay is not newly live validated and
cannot promise the old time. Its envelope includes the newer steering-rate gate.
The 13.2597 record retains the actual executed runtime and dependency-version
manifest. `controller.yaml` contains effective settings; runtime/config may contain
old defaults that those settings override.

Console equivalents, with the same automatic setup:

```powershell
python autodrive_devkit/racing_gui.py --cli list
python autodrive_devkit/racing_gui.py --cli map --track new_track --laps 3
python autodrive_devkit/racing_gui.py --cli run --preset 13p26s_20261027 --laps 3
python autodrive_devkit/racing_gui.py --cli stop
```

No separate bridge terminal or manual sourcing. Keep Unity active at normal speed.
Another controller must be stopped before starting: ownership is exclusive and
unrelated launches are never killed. See the GUI log for build errors/output paths.
Archives are in `saved_profiles/`, outside ignored diagnostics. Keep those curated
archives when moving machines. Raw bags remain optional ignored diagnostics.

**Autosave:** fresh completed runs compare clean new lap candidates with the best
for the selected track. The first finish crossing is skipped because it can include
mapping/planning. Subsequent paired lap counts/durations/collision counts/reset
epochs/simulation stamps come from one bridge packet on
`/autodrive/roboracer_1/lap_state`, avoiding cross-topic delivery order. Faults,
recovery, acquisition, pace changes, resets, collisions and inconsistent crossing
times invalidate a lap. Inherited Unity best-time values are never used. Only a
normally finished run is promoted. Tiny candidate metadata is written while moving;
map/image/compressed graph/path/velocities/settings/runtime/evidence are copied
**after stopping** to a staged, validated and checksummed folder, then renamed.
Old records remain intact. `diagnostics/launcher_map_*/best_candidate.json` records
the candidate; `autosave_result.json` explains saving, skipping or any archive error.
Generic replay also requires exact reconstructed/stored velocity-array equality.

Verified: hidden native Windows Tk construction/selection/defaults; console listing;
**303 automated tests passed**, plus changed-file lint, installed ROS constructor,
archive replay checksum checks and the launcher's Docker/build preparation. New live GUI/autosave acceptance
and historical-track compatibility replay remain pending; retained 13.2597 driving
evidence belongs to the original trial. No driving was started for GUI checks.


Last updated: 2026-10-27. This is the reproducible testing reference for future sessions.

## Current single-command operation: map, optimize, drive at full profile

The default `pace_mode=full` maps conservatively, stops to save/validate the map
and calculate the route once, then sets the complete track-dependent speed
envelope while the racing controller is disabled and enables racing. No lap-based
pace ramp or reset between phases is required. Acceleration remains bounded;
"full" selects the complete profile, not an instantaneous speed jump. An aligned
car accelerates immediately. If the stopped pose is more than 0.10 m off the line
or 0.12 rad misaligned, an initial 0.5 m/s capture cap releases after 0.75 physical
seconds of measured alignment. Capture is not repeated on every lap.

Verified container/build/overlay setup is required as documented below. From
PowerShell, with Unity in Autonomous and no other driving stack running:

```powershell
docker exec -it roboracer-feature1-live bash /home/autodrive_devkit/src/autodrive_devkit/scripts/run_map_and_race.sh meters_per_encoder_unit:=0.059
```

Press Unity Connect when the bridge is listening if it does not reconnect itself.
The normal default `race_laps=0` keeps full-speed driving active until stopped.
For a bounded end-to-end test, append `race_laps:=3`. Historical progression is
still available with `pace_mode:=progressive`; that mode increases the cap every
two clean laps and stops after validation at its effective ceiling.

The explicit 0.059 encoder conversion above is the vehicle prior used in the live
tests, not a newly learned calibration or a track coordinate. Omitting the option
still restores the older calibration file. Do not silently mix those experiments.
The retained combined vehicle settings are acceleration 2.0 m/s^2 and preview
0.12 s; braking 1.5 m/s^2, grip and clearance settings are unchanged. Three saved-map
circuits recorded best/last Unity times 14.0571/14.0611 s, zero collisions, before
this final orchestration change. See RACING_PROGRESS.md for fresh end-to-end evidence.

The optimizer uses quadratic/quartic steering-variation seeds, followed by the
lap-time SQP. Every accepted seed must improve the actual periodic speed-envelope
time and pass dense nonlinear footprint/steering validation. Planning and tracking
now use consistent steering-rate budgets and configured vehicle maximum speed.
No track-specific section IDs, coordinates or velocity overrides are used.

**Latest localization fix:** weak-axis search now grows with unobserved travel,
capped at 1.5 m; ordinary local ICP bounds and lateral/yaw correction gates remain
unchanged. Recorded failure replay passes; two saved-map route circuits at the
2 m/s envelope passed without collisions or localization stops. Full details,
mathematics, limitations and evidence are at the top of RACING_PROGRESS.md.
All driving processes were stopped after validation.

**Automatic pace defaults (latest):** map/plan/localize once, acquire at
0.5 -> 1.0 -> 1.5 -> 2.0 m/s, then request another 0.5 m/s after each two clean
route laps. `maximum_pace` defaults to 12 m/s but is clipped to the cached route's
configured grip/steering-rate/acceleration/braking speed-profile peak. A final
partial increase is allowed. Two clean laps at that effective ceiling trigger
`maximum_pace_validated` and a controlled stop. `race_laps=0` (default) permits
running until that gate; an explicit positive race_laps stops earlier if reached.
The path is never replanned in the racing loop. This validates the chosen model
envelope, not the unknown physical friction limit.

Verified replay command (run only while the car is stopped; use the source path
explicitly in PYTHONPATH when comparing unbuilt changes against installed code):

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
base=/home/autodrive_devkit/src/autodrive_devkit
root="$base/diagnostics/localization_trace_20261027T163646Z"
cd "$base"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
PYTHONPATH="$base:$PYTHONPATH" python3 scripts/replay_map_localizer.py \
  "$root/run" "$root/bag" --stop-after 24 --output "$root/run/recovered_replay.json"
```

For a future targeted recording, start the command below before launching the
combined stack; choose a fresh host-persistent output path. Stop this recorder
with SIGINT to its verified owned PID after the run so metadata flushes cleanly.
Do not use simulator odometry to initialize/control/localize; it is evaluation
data only. This exact topic set was recorded successfully for the current fix.

```bash
ros2 bag record -o "$base/diagnostics/FRESH_RECORDING/bag" \
  /clock /tf /tf_static /autodrive/roboracer_1/lidar /autodrive/roboracer_1/odom \
  /local_odometry/lidar_odometry /local_odometry/filtered /local_odometry/status \
  /pose /map_localization/status /nmpc/status /race_session/status
```

**Reboot recovery verified:** Windows localhost:4567 connection had returned WinError
10055 while the same bridge connection succeeded inside Docker. User chose to
restart Windows rather than inspect unrelated applications. No network settings
were changed and no unrelated processes were closed. After resume, limit the
network check to this port/bridge; do not inventory the user's computer. The
passive bridge was stopped. After reboot, Docker/container startup, the narrow
Windows localhost TCP check and actual Unity sensor transport all succeeded.
Reference footprint restoration is now implemented and passed saved-map checks;
see the top checkpoint in RACING_PROGRESS.md for the current live trial.

Planner feasibility restoration may repair a reference before curvature descent.
The first accepted replacement must already satisfy dense full-body clearance;
steering can be restored over subsequent private steps. If a linearized clearance
prediction is optimistic, retry from the unchanged iterate with the observed
model error and additional critical footprint samples. Physical clearance is
unchanged, and no unsafe reference can become an exported fallback. This planning
work runs while stopped, once per map. Reports label feasibility_restored explicitly.

**New-track single invocation:** after building and selecting Unity Autonomous at
its reset start, run the command below. Do not also start a bridge or wall follower.
It maps, stops automatically for saving/planning, switches to static localization
at the current mapped pose, then runs progressively faster laps without a reset.
The first live end-to-end validation is in progress; see `RACING_PROGRESS.md`.

After a pause, start the bridge first, then bundle Reset + Autonomous + Connect
into one user prompt whenever possible. Do not request a reset between normal
mapping and racing phases. Tracker acquisition begins at 0.5 m/s and advances in
at most 0.5 m/s steps, with fresh sustained alignment at every step; direct
0.5-to-2.0 m/s requests are rejected by the rolling pace guard.

Current combined defaults use `racing_combined.yaml`: the established grip/throttle
settings with 0.52 rad steering authority for sharp tracks. The old standalone
`racing_grip_profile.yaml` remains at 0.35 rad. Offline planning and online tracking
both apply the configured steering slew limit to their cached speed envelope;
acceleration/braking passes still smooth the result. Paths are calculated once
while stationary, not recomputed per control callback.

Mapping raster defaults are 5 cm and `min_pass_through: 0` (at least one observed
ray, because Karto uses a strict greater-than test). Zero-observation cells remain
unknown and blocked. This resolves beam-sampling holes in the recorded new-track
map without filling unknown cells. The saved-data replay passes final full-body,
seam and steering validation; fresh end-to-end Unity validation is still pending.

After a pause, Docker Desktop may be stopped. This host's verified executable is
`%LOCALAPPDATA%\Programs\DockerDesktop\Docker Desktop.exe`, not the Program Files
path. Start it hidden, then `docker start roboracer-feature1-live` if the retained
container is exited. Starting the container alone does not start the driving stack.

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
bash /home/autodrive_devkit/src/autodrive_devkit/scripts/run_map_and_race.sh
```

This session's verified staged workspace is `/tmp/mapping_ws`; after a normal build
in `/home/autodrive_devkit`, source that workspace's `install/setup.bash` instead.
Unity may reconnect automatically; otherwise press Connect when the bridge listens
on port 4567. Physics-time mode is enabled by this launch. Starts mapping at 1.5 m/s,
racing at 2 m/s, up to 5.5 m/s after two clean route lengths per 0.5 m/s increase;
stops automatically after 20 full racing route lengths. `race_laps:=0` runs until
interrupted. Adjust `mapping_speed`, `initial_pace`, `maximum_pace`, `race_laps` as
launch arguments. Use a new `output_dir` for every run; evidence is never overwritten.

`meters_per_encoder_unit:=0.0` (default) restores `calibration_file`. A positive
explicit conversion instead selects a vehicle prior and ignores that file. Current
comparison command adds `meters_per_encoder_unit:=0.059`, the nominal wheel-radius
prior for radian encoders. This trial is not yet validated as a replacement default;
the old calibration JSON is preserved. Do not silently restore both conversion modes.

There is one actuator owner `/race_driver`, with the mapping process fully exited
before the racing process starts. Bridge/frontend/EKF remain alive through normal
handoff. SLAM exits before static localization starts. No mapping or path planning
runs during racing; pace updates only the cached velocity envelope. Ctrl+C disarms
and stops owned children. The bridge watchdog still rejects stale/multiple writers.

After localization, the coordinator now records `acquiring_path` and uses a
0.5 m/s ceiling (or a lower requested initial pace). It requires measured lateral
error <0.10 m and heading error <0.12 rad for 0.75 physical seconds before releasing
the initial racing pace. This avoids accelerating while joining the line from a
mapping stop. No reset is required. The phase times out stopped after 30 s; faults
and stale/recovering localization cannot pass it. Live validation is pending.

Lap return is latched independently of stopping location. Mapping continues until
the current speed/steering predict a clear zero-throttle full-body stopping sweep
for 0.3 s; this avoids parking halfway out of a hairpin. The prediction uses the
existing conservative coasting prior and steering-hold expiry, not active braking.
The post-stop tracker clearance check remains independent and mandatory.

Static localization accepts partial map geometry only with the valid synchronized
frontend prior: parallel walls correct lateral position/yaw while calibrated
odometry carries distance along the corridor. Status includes partial_geometry and
distance_since_full_match_m, and published covariance is larger in the weak mode.
Empty/lost/rank-one scans and failed residual/innovation gates still reject.

Map localization first performs Huber alignment, then polishes the inlier system.
Status reports both `raw_residual_m` and inlier `residual_m`; overlap counts inliers
over all finite returns. Gross minority correspondences cannot veto an otherwise
consistent fit, while the existing RMS and minimum-overlap gates still reject
broad map mismatch. No rejected fit is published as a map measurement.

Formal 3D Hessian rank is insufficient for raster walls. Localization also reports
`normal_diversity`: the smaller eigenvalue of weighted 2D wall-normal information
divided by its trace. Below 0.02, it carries weak translation from synchronized
odometry and fits strong translation/yaw. This prevents pixel stair steps from
acting as forward-position landmarks. The check is independent of map orientation
and yaw/translation units. Do not bypass it with a larger residual/search gate.
The new exporter scripts/export_karto_scans.cpp builds with the same includes and
libraries as replay_karto_dataset.cpp below; run `/tmp/export_karto_scans PREFIX
OUTPUT.jsonl` while stopped to audit actual stored scans. It does not drive.

Offline corridor extraction uses the known stopped pose to choose its observed-
free connected component. Disconnected exterior observations remain disconnected;
no cells are filled or joined to create a route. Unseeded extraction still rejects
significant component ambiguity. A selected component must be a closed single-
infield circuit, and the entire generated path must pass the existing dense checks.

When ending a trial manually, disable the driver and wait for the supervisor to
exit before sending another interrupt or starting a replacement. Disabling can
already trigger supervisor cleanup; a second interrupt during its child waits can
leave background processes. Confirm owned PIDs/parameter paths before terminating
any leftovers. The duplicate-stack guard must remain enabled.

In long parallel-wall starts, the combined frontend enables partial scan geometry:
LiDAR corrects observed lateral/yaw modes while synchronized calibrated encoders and
IMU seed the unobservable forward mode, with inflated covariance. It does not use
such partial scans to learn wheel conversion. Empty/bad/stale scans remain failures.

Read `RACING_PROGRESS.md` for current acceptance results. Features 3-5 now have one
integrated mapping/localization launch; use the new workflow below for normal driving.
Earlier Feature 1/2 commands are historical diagnostics/watchdog reproduction steps.
The numerical gap steering is reused, while normal throttle uses measured-speed feedback.

## Current workflow: Features 3-5 together

All commands below run in the ROS Humble container unless marked PowerShell. Do not
also run `bringup_headless.launch.py` or a separate wall-follow process: this launch
already owns the bridge and controller. Actuator ownership is `/mapping_controller`.
Startup is deliberately disabled until an explicit enable request. The compatibility
`wall_follow.launch.py` now includes this complete launch; `wall_follow_node` delegates
to the replacement controller. The archived driver is `legacy_gap_node` and is only
selected by the Feature 2 reproduction launch.

### Dependencies and building

Verified in the live `roboracer-feature1-live` container: ROS Humble/Python 3.10,
`robot_localization`, SciPy, SLAM Toolbox 2.6.10, and Nav2 map saver installed with apt.
Fresh Dockerfiles include these dependencies. **TF packages must be >=0.25.24** on
Humble: 0.25.23 froze SLAM during live tests. A GDB thread backtrace showed the
`waitForTransform`/`testTransformableRequests` deadlock, explicitly fixed by
[the upstream 0.25.24 changelog](https://github.com/ros2/geometry2/blob/humble/tf2_ros/CHANGELOG.rst).

For an existing old `penn-challenge` image/container, verified install commands:

```bash
apt-get update
apt-get install -y ros-humble-robot-localization python3-scipy \
  ros-humble-slam-toolbox ros-humble-nav2-map-server \
  ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-py ros-humble-tf2-ros-py
dpkg-query -W ros-humble-tf2-ros
```

The live agent uses an isolated container-local build to avoid writing generated build
outputs into the Windows source tree. Verified recipe (repeat to copy new files):

```bash
source /opt/ros/humble/setup.bash
mkdir -p /tmp/mapping_ws/src/autodrive_devkit
tar -C /home/autodrive_devkit/src/autodrive_devkit \
  --exclude=./diagnostics --exclude=./.git --exclude=__pycache__ -cf - . \
  | tar --warning=no-timestamp -C /tmp/mapping_ws/src/autodrive_devkit -xf -
cd /tmp/mapping_ws
colcon build --packages-select autodrive_roboracer
source /tmp/mapping_ws/install/setup.bash
```

Alternatively build the normal `/home/autodrive_devkit` workspace with colcon and source
its `install/setup.bash`. Do not source an old install after the new overlay. All Python, entry-point, and launch/config changes require rebuilding for live tests. Plain Python test/replay commands can prepend mounted source to PYTHONPATH. However,
ROS installed console entry points were observed loading the installed distribution
copy despite that setting. **Rebuild after every Python edit before live `ros2 run`
or `ros2 launch` tests**, not only after entry-point/config edits. Verify live parameters
and diagnostic fields to establish which implementation is actually running:

```bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
```

The mapping and odometry launches set BLAS/OpenMP thread counts to one. This avoids
oversubscribing CPUs for tiny 3x3 ICP systems while Unity and SLAM are active. If running
the odometry adapter directly, set `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` yourself.

### Start, connect, arm, and stop

1. Start Unity with `"AutoDRIVE Simulator.exe" -force-d3d11` (PowerShell uses `&` as
   below). Reset it to the start and select Autonomous mode **before** starting a fresh
   mapping session. A simulator Reset during mapping teleports the car and invalidates
   the current SLAM session; stop/restart the complete stack afterward.
2. Start exactly one mapping launch in a sourced terminal. Verified active mapping:

```bash
RUN=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/map_$(date -u +%Y%m%dT%H%M%SZ)
ros2 launch autodrive_roboracer mapping.launch.py output_dir:="$RUN"
```

3. Press **Connect** in Unity if it shows Disconnected. Manual Connect was necessary in
   earlier tests; later restarts sometimes reconnected automatically. Verify fresh
   sensor status rather than assuming either behavior. Leave the car stationary until
   `/local_odometry/status` and `/mapping_session/status` show `tracking_valid: true`.
   Mapping normally begins while the car is stationary. `/map` must contain walls.

```bash
ros2 topic echo /local_odometry/status --once
ros2 topic echo /mapping_session/status --once
ros2 topic echo /mapping_controller/status --once
```

4. Arm only the integrated driver, then disarm to request coasting:

```bash
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: false}'
```

Default straight target is 1.5 m/s, throttle cap 0.30, with upward slew limited to 0.035 normalized units/s. Corners and stopping distance
lower the target. Speed settings are in `config/mapping_controller.yaml`. Zero throttle is a coast request. The
independent socket watchdog still enforces 0.25 s command expiry and publisher ownership.
The controller additionally gates on fresh LiDAR/filtered velocity/odometry health,
timestamped SLAM TF, and scan-map agreement. Inspect `reason` in controller status if
it stays stopped. Do not increase speed to compensate for recurring health failures.

### Bounded test and synchronized recording

Verified helper starts raw rosbag capture, checks stationary map health, enables for a
bounded interval, disables, records five seconds of coast-down, and finalizes the bag:

```bash
python3 /home/autodrive_devkit/src/autodrive_devkit/scripts/validate_mapping.py \
  "$RUN/drive" --seconds 40
python3 /home/autodrive_devkit/src/autodrive_devkit/scripts/summarize_mapping.py \
  "$RUN/drive/evaluation.jsonl"
```

It stops early for collision-count increase or estimated speed above 2.1 m/s for
more than 0.3 s; use `--max-speed` to select a different explicit test ceiling. That is
an independent test abort ceiling, not the controller's target or acceptance limit.
GT odometry is subscribed **only by this evaluation helper**, not the live estimator,
SLAM, or controller. Error summaries align the initial heading/position; they do not
fit a whole-trajectory alignment that could hide drift. Compare full trajectory and
map overlay before claiming a closed consistent lap. The preliminary response model
uses only sensor-estimated speed, reports held-out error, and never alters tuning.

Host-persistent output under the source bind mount includes `odometry_*.jsonl`,
`control_*.jsonl`, `mapping_*.jsonl`, learned `encoder_calibration.json` when available,
and helper subdirectories with `evaluation.jsonl`, `summary.json`, bag and console log.
Partial/draft maps and failed runs remain useful evidence; do not delete them to make
a later run look clean. Bags exclude the camera to reduce load. Manual equivalent:

```bash
ros2 bag record -o "$RUN/bag" /autodrive/roboracer_1/lidar \
  /autodrive/roboracer_1/imu /autodrive/roboracer_1/left_encoder \
  /autodrive/roboracer_1/right_encoder /autodrive/roboracer_1/throttle \
  /autodrive/roboracer_1/steering /autodrive/roboracer_1/collision_count \
  /autodrive/roboracer_1/lap_count /local_odometry/filtered /local_odometry/status \
  /mapping_controller/status /mapping_session/status /map /pose /tf /tf_static
```

Optional ground-truth evaluation adds `/autodrive/roboracer_1/odom`. Stop rosbag with
Ctrl+C and verify `metadata.yaml` and a readable `.db3` before removing a container.

### Save the graph and occupancy map

Disable first, wait for the actual car to stop, then request a save:

```bash
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: false}'
ros2 service call /mapping_session/save std_srvs/srv/Trigger '{}'
ros2 topic echo /mapping_session/status --once
```

The request returns immediately. Wait for `save_status: saved draft: <prefix>`; a
failure is explicit. Verify `<prefix>.posegraph`, `.data`, `.yaml`, `.pgm`, and
`.manifest.json`. Occupancy alone cannot restore SLAM Toolbox graph localization.
All saves are drafts with `map_reviewed_complete: false`; saving does not approve an
incomplete loop. The return-to-start candidate is a heuristic requiring >15 m motion,
position near start, and similar heading; manually review closed topology/seam and
the recorded trajectory before moving to Feature 6.

### Reload and localize

Stop the mapping launch, reset Unity to the same start pose, then run this alternative
launch using the exact saved prefix (without extension):

```bash
ros2 launch autodrive_roboracer mapping.launch.py mode:=localization \
  map_file:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/SESSION/track_PREFIX \
  output_dir:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/localization_SESSION
```

It validates graph files before starting the bridge, starts disabled, and uses the
map pose [0,0,0] as the initial region. Reconnect Unity. Confirm `/map`, valid scan-map
agreement, and one `map -> odom -> roboracer_1` chain before arming. For a different
known starting location use the standard `/initialpose` PoseWithCovarianceStamped API
(RViz 2D Pose Estimate); do not seed from simulator GT. Require successful stationary
and short-motion relocalization evidence on the saved graph. A draft graph can test
the persistence mechanism, but cannot satisfy completed-track acceptance.

### Shutdown and troubleshooting

Disarm, wait for measured speed below 0.05 m/s, stop recorders, then Ctrl+C the launch
in its owning terminal. Verify no duplicate bridge, EKF, adapter, controller or SLAM
process remains before starting another stack. SIGINT sent to a background launch in
this environment did not always reap every child, producing duplicate TF/measurement
publishers. For the dedicated agent-owned container, `docker restart roboracer-feature1-live`
(PowerShell) cleanly clears its process tree while preserving its filesystem and host
recordings. Restarting is not the same as removing/recreating it: apt packages and
`/tmp` builds are lost on removal. Never restart unrelated user containers.

If ROS CLI discovery hangs after a timed-out command, `ros2 daemon stop` followed by
`ros2 daemon start` cleared a stale daemon during these tests. Check actual process
count and live telemetry too. A process existing, a connected socket, or a fresh TF
alone does not prove autonomous mapping works.

Automated checks, verified pattern:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m unittest discover -s /home/autodrive_devkit/src/autodrive_devkit/test -p 'test_*.py' -q
```

The next section preserves the original simulator setup and earlier feature procedures.

## Main workflow: user's Windows simulator and penn-challenge container

The user supplied the commands in this section. Their normal Windows simulator workflow
remains the primary manual acceptance route. The exact Windows executable location is
was verified from the running process as:
`C:\Users\alexr\Downloads\autodrive_simulator_practice_windows\autodrive_simulator\AutoDRIVE Simulator.exe`.
The checked-in executable is Linux-only.

### 1. Start Docker Desktop and the Windows simulator

From PowerShell in the directory containing the Windows executable:

```powershell
# User's command: "AutoDRIVE Simulator.exe" -force-d3d11
& '.\AutoDRIVE Simulator.exe' -force-d3d11
```

Keep the simulator in Manual mode for Feature 1. Connect to the bridge at port 4567 once
the bridge starts: **press the simulator's Connect button manually**. Starting the bridge
or selecting Autonomous mode does not perform this step. On 2026-10-24 the user confirmed
the status changed from Disconnected to Connected only after pressing Connect.
Use IP `127.0.0.1` and port `4567` for this local Windows/Docker port-forwarded setup.
Use the simulator's manual controls for the slow straight/turn tests.
Do not run `wall_follow_node` for these passive/manual acceptance checks.

Status: Windows process and live bridge telemetry verified after the user's manual connection.

### 2. Create the devkit container, build, and start the bridge

From PowerShell at the repository root, use the user's command:

```powershell
docker run --platform linux/amd64 --name penn-challenge --rm -it -p 4567:4567 -v "${PWD}/autodrive_devkit:/home/autodrive_devkit/src/autodrive_devkit" --entrypoint /bin/bash penn-challenge
```

Inside that container:

```bash
cd /home/autodrive_devkit
source /opt/ros/humble/setup.bash
colcon build --packages-select autodrive_roboracer
source install/setup.bash
ros2 launch autodrive_roboracer bringup_headless.launch.py
```

Build after source edits: an old install can otherwise omit the new executable/launch.
`bringup_headless.launch.py` starts the ROS bridge, not the simulator executable.

Status: package build and bridge startup verified in an isolated container workspace.
Port-forwarded Windows-simulator transport remains part of manual acceptance.

### 3. Run the new passive diagnostics in a second terminal

```powershell
docker exec -it penn-challenge bash
```

Inside:

```bash
source /opt/ros/humble/setup.bash
source /home/autodrive_devkit/install/setup.bash
ros2 launch autodrive_roboracer sensor_diagnostics.launch.py include_ground_truth:=true
```

The launch writes to `/home/autodrive_devkit/src/autodrive_devkit/diagnostics`, visible on
Windows as `autodrive_devkit/diagnostics`. `include_ground_truth` is optional and defaults
to false. All optional odometry records are labeled evaluation-only.

Other supported launch arguments:

```bash
ros2 launch autodrive_roboracer sensor_diagnostics.launch.py \
  output_dir:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/manual_run \
  report_period:=1.0 stale_timeout:=0.5 \
  topic_prefix:=/autodrive/roboracer_1
```

Direct execution also works, but its default is `~/roboracer_diagnostics`, which is not
inside the Windows bind mount. Always specify a persistent directory when running directly:

```bash
ros2 run autodrive_roboracer sensor_diagnostics_node --ros-args \
  -p output_dir:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics
```

Expect initially `missing`, then `fresh` for valid arriving streams, or `invalid` with
issues. The next line summarizes LiDAR, raw encoder changes, IMU readings, and feedback.
JSONL includes full frame/header timing information. `None`/JSON `null` means not yet
available or deliberately not inferred. Diagnostics use best-effort sensor-data QoS,
compatible with the current reliable bridge and best-effort publishers.

Status: actual ROS synthetic message transport, staleness, recording, and no actuator
publishers verified. See the runtime results section for simulator-generated data.

### 4. Optionally record raw messages in a third terminal

Open another `docker exec -it penn-challenge bash`, then:

```bash
source /opt/ros/humble/setup.bash
source /home/autodrive_devkit/install/setup.bash
bag_path=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/bag_$(date -u +%Y%m%dT%H%M%SZ)
mkdir -p /home/autodrive_devkit/src/autodrive_devkit/diagnostics
ros2 bag record -o "$bag_path" \
  /autodrive/roboracer_1/lidar \
  /autodrive/roboracer_1/imu \
  /autodrive/roboracer_1/left_encoder \
  /autodrive/roboracer_1/right_encoder \
  /autodrive/roboracer_1/throttle \
  /autodrive/roboracer_1/steering \
  /autodrive/roboracer_1/lap_count \
  /autodrive/roboracer_1/lap_time \
  /autodrive/roboracer_1/last_lap_time \
  /autodrive/roboracer_1/best_lap_time \
  /autodrive/roboracer_1/collision_count \
  /autodrive/roboracer_1/odom /tf /tf_static
```

Do not use `--use-sim-time`: this bridge does not publish `/clock`. The bag preserves raw
messages and their timing for later alignment/replay; recording does not magically
synchronize acquisition times. JSONL is a periodic summary and cannot replace the bag.

Press Ctrl+C in the recorder, then inspect:

```bash
ros2 bag info "$bag_path"
```

Status: installed Humble rosbag2 CLI/options verified; raw recording still needs an
actual recording result before marking its end-to-end acceptance complete.

### 5. Manual test sequence and expected outcomes

1. Record 10 seconds stationary: all expected streams have nonzero message counts;
   note measured rates, frame IDs, and any validity issues.
2. Drive slowly straight, then make slow left and right turns. Compare left/right raw
   encoder changes and IMU Z angular velocity; annotate which maneuver occurred when.
3. Stop the car, then stop the bridge. Within approximately `stale_timeout + report_period`,
   existing streams should report `stale`. Restart the bridge and reconnect the simulator;
   the first returning message starts a new rate window.
4. After some motion/history, reset the simulator. Inspect reset-candidate and timestamp
   events. Zero-history resets may not be observable; wall-clock header timestamps need
   not reverse. Do not substitute normal lap-time rollover for reset evidence.
5. Stop diagnostics and rosbag with Ctrl+C. The diagnostic JSONL should end with
   `session_end`. Check bag metadata using `ros2 bag info`.
6. Stop the simulator and bridge before exiting the container shell. Because the container
   uses `--rm`, verify that all desired data is already in the bind-mounted directory.

From Windows, validate the newest log after shutdown/container removal:

```powershell
$log = Get-ChildItem autodrive_devkit/diagnostics -Filter 'sensor_diagnostics_*.jsonl' -Recurse |
    Sort-Object LastWriteTime -Descending | Select-Object -First 1
Get-Content -LiteralPath $log.FullName | ForEach-Object { $_ | ConvertFrom-Json } |
    Select-Object -Last 1
```

Expected final record type: `session_end`. Preserve the log and bag paths plus observations
for Feature 1 review. No future driving features should be implemented before that review.

### Existing autonomous controller command, retained for later reference

These are the user's existing commands; they are not the Feature 1 manual test:

```powershell
docker exec -it penn-challenge bash
```

```bash
source /opt/ros/humble/setup.bash
source /home/autodrive_devkit/install/setup.bash
ros2 run autodrive_roboracer wall_follow_node
```

## Automated checks

Host PowerShell, at repository root:

```powershell
$env:PYTHONPATH = (Resolve-Path autodrive_devkit).Path
python -B -m unittest discover -s autodrive_devkit/test -p test_gap_controller.py -v
python -B -m unittest discover -s autodrive_devkit/test -p 'test_sensor_diagnostics*.py' -v
```

Expected: 20 existing tests and 20 diagnostic-core tests pass; the ROS integration test
skips on a host without `rclpy`. In a sourced ROS container, run the same discovery with
`python3`; the transport test should pass rather than skip:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -B -m unittest discover \
  -s /home/autodrive_devkit/src/autodrive_devkit/test \
  -p 'test_sensor_diagnostics*.py' -v
```

Preserve `$PYTHONPATH` after sourcing ROS; overwriting it hides `rclpy` and can cause a
misleading skip. The integration test publishes synthetic sensors only in the isolated
`/feature1_transport_test` namespace and never publishes actuator commands.

## Agent runtime experiments and troubleshooting

Verified on 2026-10-24:

- Docker CLI initially failed because `dockerDesktopLinuxEngine` did not exist.
- Starting Docker Desktop restored the engine; `penn-challenge:latest` was already local.
- WSL Ubuntu starts, but did not provide ROS or Xvfb commands on PATH. The existing Docker
  image provides ROS 2 Humble, Python 3.10, Xvfb, and Mesa OpenGL libraries, but no working
  Vulkan rendering backend was found for this Unity build.
- Built in `/tmp/feature1_ws` after copying the mounted devkit there, avoiding changes to
  the user's installed container workspace.
- A temporary container named `roboracer-feature1-check` uses source and read-only
  simulator bind mounts. Runtime logs go to the persistent `diagnostics/` directory.

Docker Desktop startup that worked from this machine's PowerShell:

```powershell
Start-Process -FilePath 'C:/Users/alexr/AppData/Local/Programs/DockerDesktop/Docker Desktop.exe' -WindowStyle Hidden
docker version
```

For agent shell scripts, piping a PowerShell here-string into `docker exec -i ... bash`
avoids nested Windows/bash quote loss. Finish the script with a comment line: PowerShell's
trailing CR then affects the comment instead of the last command.

The first no-graphics attempt ran the Linux executable with:

```bash
timeout --kill-after=3 35 './AutoDRIVE Simulator.x86_64' \
  -batchmode -nographics -ip 127.0.0.1 -port 4567 -logFile simulator.log
```

It initialized Unity, emitted unsupported shader errors, and yielded no observed sensor
messages. A plain `timeout` without `--kill-after` was insufficient because the simulator
did not exit promptly on TERM. This is a failed telemetry check, not a working simulation.

Additional Linux experiments:

- Xvfb with `-batchmode -force-glcore`: Unity reported OpenGL Core was not built into
  the player, graphics initialization failed, and it segfaulted. No telemetry.
- Xvfb with `-batchmode` and default renderer: Unity reported `Vulkan detection: 0`
  and `No supported renderers found, exiting`. No telemetry.
- These failures do not apply to the user's working Windows/D3D11 simulator.
- Synthetic ROS recording succeeded separately: 195 messages (97 LiDAR, 98 IMU) in
  `diagnostics/synthetic_full_20261024T205102Z/bag`. The first shorter bag attempt contained zero messages because
  publishing stopped before recorder discovery; it is not accepted as recording evidence.
- The installed launch was checked with `timeout --signal=INT --kill-after=3 4 ros2 launch
  ...`; diagnostics finalized JSONL with `session_end`. Timeout exit 124 is expected for
  that deliberately bounded test.

## Verified Windows live session

The user started Unity with `-force-d3d11`, selected Autonomous mode, and initially saw
Disconnected. No Windows listener existed on port 4567: the first isolated test container
had not published that port. The agent started a separate container with `-p 4567:4567`.
The user manually pressed **Connect**, after which the bridge logged `Connected!` and
real sensor messages arrived. **Always include this manual Connect step.**

The known-working temporary live setup was created from repository-root PowerShell:

```powershell
docker run -d --platform linux/amd64 --name roboracer-feature1-live -p 4567:4567 `
  --mount "type=bind,source=${PWD}/autodrive_devkit,target=/home/autodrive_devkit/src/autodrive_devkit" `
  --entrypoint /bin/bash penn-challenge -lc 'sleep infinity'
```

Inside this container, direct module execution was used to avoid relying on an older
installed package. Each long-running command goes in its own `docker exec -it ... bash`:

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -u -m autodrive_roboracer.autodrive_bridge
```

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -u -m autodrive_roboracer.sensor_diagnostics_node --ros-args \
  -p output_dir:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/manual_live \
  -p include_ground_truth:=true
```

Use the earlier rosbag command in another terminal. Prefer the main build/launch workflow
for normal ongoing use. Before creating any port-published container, inspect `docker ps`:
`penn-challenge` and `roboracer-feature1-live` cannot both publish host port 4567.

Live evidence is in `diagnostics/windows_live_20261024T205316Z/`:

- Initial publication rates about 17 Hz; LiDAR has 1081 beams with 1035 finite returns,
  46 positive-infinity no-returns, and zero invalid ranges at the initial position.
- Stationary feedback: throttle/steering zero; both encoder changes zero.
- Before any completed lap, `last_lap_time` and `best_lap_time` are positive infinity.
  The code now represents these as unavailable lap results, not corrupt scalar data.
  The first live log used the previous interpretation; subsequent sessions use the fix.
- During the user's manual driving, both encoder positions increased, world position
  changed, and IMU yaw rate changed sign (examples: -1.3522 and +0.9467 rad/s).
- Steering feedback included values near +/-0.5236. Its units are recorded raw and must
  not be assumed identical to the normalized steering-command topic. Encoder conversion
  also remains unverified. Motion recordings include collisions and are sensor checks,
  not clean vehicle-identification experiments.

Completed live acceptance:

- After the user stopped/reset, the agent restarted its own bridge. All streams became
  stale; the user pressed Connect again, and messages recovered. Manual Connect is also
  needed after restarting/replacing the bridge or a reset that disconnects the simulator.
- Resumed telemetry showed lap count 5 -> 0, collision count 42 -> 0, and zero encoder
  positions. Diagnostics recorded one reset candidate and reset derivative baselines.
  A reset cannot be observed while no packets are arriving; evidence is reported on recovery.
- A separate corrected diagnostics session after reset verified every stream fresh,
  with `last_lap_time` and `best_lap_time` explicitly unavailable instead of invalid.
- The live bag finalized with **70,642 messages / 13 topics / about 488 seconds**;
  `bag_info.txt` records exact counts. Both JSONL sessions end with `session_end`.
- The agent removed `roboracer-feature1-check` and read its synthetic JSONL/bag from
  Windows successfully. The live bag was also opened read-only from Windows and its
  message count verified. Bind-mounted recording persistence is confirmed.
- Intermittent incoming gaps exceeded 0.5 seconds. Preserve these observations for
  future timing/watchdog design rather than assuming LiDAR's advertised 40 Hz is delivered.

End-of-iteration state: diagnostics and rosbag recording are stopped; the bridge in
`roboracer-feature1-live` is still running and owns host port 4567. Check `docker ps` to
refresh this state in a later session. To release that port before using the user's
normal `penn-challenge` command:

```powershell
docker stop --timeout 2 roboracer-feature1-live
docker rm roboracer-feature1-live
```

These commands stop/remove only the agent-created container; they leave bind-mounted
logs intact. Recreate/start the preferred bridge and manually press Connect afterward.

## Feature 2: watchdog with the retained gap follower

Feature 2 is a bridge command gate, plus a temporary launch using the existing gap
controller. It does not implement mapping, local odometry, or a measured-speed controller.
Read the derivation and acceptance evidence in `RACING_PROGRESS.md`.

### Normal bounded-throttle driving test

1. Check `docker ps` and stop any old bridge before starting another on port 4567.
2. Start Unity with the user's Windows command, reset to the track start, and select
   Autonomous mode. The test controller starts driving as soon as valid scans arrive.
3. Start the user's `penn-challenge` container with the existing bind mount and `-p 4567:4567`.
4. Inside the container:

```bash
cd /home/autodrive_devkit
source /opt/ros/humble/setup.bash
colcon build --packages-select autodrive_roboracer
source install/setup.bash
ros2 launch autodrive_roboracer feature2_gap_test.launch.py \
  max_throttle:=0.12 command_timeout:=0.25
```

This launch starts **both** the bridge and the existing wall-follow node. Do not also
start `bringup_headless.launch.py`, another gap follower, or teleop alongside it. The
bridge restricts commands to `/wall_follow_node`; the original YAML is loaded with a
0.12 throttle override, leaving the normal saved tuning untouched.

5. Press **Connect** manually in Unity when the bridge is ready. If Unity reconnects
   automatically, confirm real telemetry rather than pressing Connect unnecessarily.
6. Observe gate state from another sourced shell:

```bash
ros2 topic echo /autodrive/roboracer_1/command_status
```

`enabled: true` means an exclusive fresh command pair is available. It does not mean
throttle must be nonzero: the follower can legitimately command zero for blocked/stale
LiDAR. A second publisher on either command topic makes both outputs zero.

The test launch shuts down its group if either main process exits. Ctrl+C stops the test.
Stopping input removes propulsion and allows coasting; this is not calibrated braking.
Use Autonomous mode for these actuator checks: Unity's Manual controls can produce
feedback independently of the bridge's permitted command pair.

### Agent fault-injection procedure

For testing bridge survival after a controller crash, start bridge and follower as
separate processes instead of the combined launch. This was the live acceptance method.
Inside the sourced container, start the bridge in one terminal:

```bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -u -m autodrive_roboracer.autodrive_bridge --ros-args \
  -p command_timeout:=0.25 -p command_owner:=/wall_follow_node
```

Press Connect after bridge startup; reset/select Autonomous before the driving phase.
In a second sourced shell:

```bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -u -m autodrive_roboracer.wall_follow_node --ros-args \
  --params-file /home/autodrive_devkit/src/autodrive_devkit/config/wall_follow.yaml \
  -p max_throttle:=0.12 > /tmp/feature2_gap.log 2>&1 &
controller_pid=$!
```

Use only the PID captured from that newly started test process. Do not use broad process
name matching. Record status, feedback, odometry, collision count, and raw commands with
rosbag before these tests:

```bash
kill -STOP "$controller_pid"   # no shutdown callback can send a stop
# Observe command timeout and both normalized outputs zero.
kill -CONT "$controller_pid"   # wait for fresh-pair recovery
```

While the normal follower is alive, another terminal can introduce a zero-valued competing
publisher. The value itself cannot explain stopping: the bridge must report two publishers
and disable the complete pair:

```bash
ros2 topic pub --rate 20 /autodrive/roboracer_1/throttle_command \
  std_msgs/msg/Float32 '{data: 0.0}'
```

Ctrl+C the extra publisher. Confirm sole ownership and fresh-pair recovery. Finally:

```bash
kill -KILL "$controller_pid"   # no controller cleanup; bridge must expire commands
```

Confirm both bridge outputs and then actuator feedback become zero. Measure speed
separately: coasting continues after zero throttle. Stop/finalize rosbag and diagnostics
with SIGINT before removing a container. Ask the user to reset if the car hits an obstacle
or a new test needs the start position. Do not implement later features as part of testing.

### Reproducible automated checks

Host PowerShell:

```powershell
$env:PYTHONPATH = (Resolve-Path autodrive_devkit).Path
python -B -m unittest discover -s autodrive_devkit/test -p 'test_command_safety*.py' -v
```

In the sourced ROS container, preserve the ROS Python paths and use `python3`:

```bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -B -m unittest discover \
  -s /home/autodrive_devkit/src/autodrive_devkit/test \
  -p 'test_command_safety*.py' -v
```

Expected: 16 core tests and one actual ROS test. The ROS test remaps the command and
status topics to `/feature2_test/*`, so it does not actuate the simulator. It uses the
same Humble metadata-preserving executor as the real bridge. Also rerun the 20 retained
gap-controller tests and the 21 diagnostics tests in ROS: **58 tests total**.

Compatibility note: normal subscription callbacks in this image's rclpy do not expose
DDS message metadata. Do not wire `CommandSafetyAdapter` to a standard executor: use
`CommandSafetyExecutor`, which retains `take_message` timestamps for its command callbacks.
The image does not expose a per-message publisher GID; ownership is checked through
publisher discovery, with source-time rejection of pre-transition queued messages.

The legacy keyboard teleop publishes on keystrokes rather than continuously. Its old
nonzero command now expires after 0.25 seconds without another key-driven publication.
The reused gap follower already refreshes both axes at 20 Hz. Do not increase the timeout
to hide a controller that has stopped publishing; add a suitable command heartbeat when
integrating another controller.

### Live acceptance evidence

Run directory: `diagnostics/feature2_20261024T211445Z/`. It contains bridge/controller
logs, diagnostic JSONL, raw rosbag, `phases.jsonl`, 20 Hz `state_samples.jsonl`, and
`live_test_summary.json`. The user reset the Windows simulator and selected Autonomous;
all driving and fault injection after that were performed by the agent.

- Max observed normalized throttle: 0.12; max observed speed: about 2.98 m/s.
- Controller paused with SIGSTOP: gate output zero observed after 0.241 s; zero actuator
  feedback after 0.291 s. The car was still coasting when resumed two seconds later.
- Competitor: 61 samples over about 3 seconds reported two throttle publishers, with
  both outputs zero throughout that detected conflict; fresh-pair operation resumed
  after competitor removal.
- Controller killed with SIGKILL: gate output zero observed after 0.267 s, actuator
  feedback zero after 0.367 s, and measured speed below 0.05 m/s after about 1.17 s.
- Collision count stayed **0** throughout the test.

Timing values are observations sampled at 20 Hz, not tighter hard-real-time guarantees.
The 0.25 s rule is evaluated at each final socket emission; observed status/feedback
include sampling, scheduling, and transport delays. Background load also caused two
expired-transport samples after the pause; those were rejected before normal operation
recovered. No tire/friction or braking parameter was inferred from this test.

Final artifacts: the raw bag has **52,228 messages over approximately 462 seconds**;
the diagnostic JSONL has 453 records and ends in `session_end`. The command test's
finite phase/observation logs are separate from the full-duration rosbag. Both setup
time and post-test stationary time are included in the bag duration.

Current end-of-Feature-2 state: the final bridge is running in the existing agent container
`roboracer-feature1-live`, connected to Unity, with `command_timeout:=0.25` and
`command_owner:=/wall_follow_node`. The controller, diagnostics, and bag recorder are
stopped. No command publishers remain, and permitted output is zero. Check `docker ps`
and `/command_status` to refresh this state in the next session. This container name is
historical; it now hosts the Feature 2 bridge. Normal `penn-challenge` setup instructions
above remain the preferred reproducible workflow.


## Current simple mapping driver

The user requested reusing the original follow-the-gap steering and minimizing tuning.
The experimental steering-arc planner was removed. Edit `target_speed` (currently
1.5 m/s), `max_throttle` (ceiling 0.30), and `wall_clearance` (0.25 m) in `config/mapping_controller.yaml` for normal
pace changes, then rebuild and restart the disabled controller. Feed-forward is kept
small; feedback and an upward throttle slew limit accommodate response changes between
runs. Do not copy the earlier experimental high feed-forward values from historical
logs. Steering remains the existing `gap_controller.py` implementation.

A helper test with `--stop-after-lap` ignores an initial nearby start-line crossing,
requires meaningful travel, and continues 2 m beyond a subsequent crossing for SLAM
closure overlap. `--after-lap-distance` changes that overlap. It then disables and
records five seconds of coast-down. A short standstill at a wall can mean no feasible
forward gap, distinct from a stale-sensor stop; inspect `reason` and `clearance_m`.
Reverse recovery has not been implemented.

## Final verified artifacts and handoff (local October 24, UTC October 25)

Successful tighter gap-following run:
`diagnostics/mapping_20261025T032930Z/close_gap/` (bag, evaluation JSONL, summary).
One lap plus closure overlap, zero collisions, peak 1.572 m/s, straight tracking error
0.132 m/s. Final settings use 0.25 m obstacle clearance and 0.45-1.0 m lookahead;
the original numerical gap implementation remains unchanged. Ordinary overspeed uses
smooth feedback; hard coasting is reserved for >0.25 m/s above reference. Brief
tracking interruptions no longer reset the upward throttle allowance to zero.

Saved prefix (host-persistent):

```text
/home/autodrive_devkit/src/autodrive_devkit/diagnostics/mapping_20261025T032930Z/track_1792899689150760724
```

Verified `.posegraph`, `.data`, `.yaml`, `.pgm`, and manifest. Local `map_review.png`
shows the completed loop, and `.raster_review.json` records its coarse topology check.
The save took about ten seconds in this run; wait for completed status, not a fixed
two-second sleep. Draft manifests intentionally do not approve future racing stages.

Verified fresh-process localization and 12-second drive:
`diagnostics/localization_final_20261025T034209Z/reload_drive/`. Its initial pose came
from the preceding SLAM estimate, not GT; all armed samples had valid tracking and
collision change was zero. Final aligned map-position error was 0.065 m. The test used
`target_speed:=0.6`; the live driver was then restored to 1.5 m/s and disabled.

To reproduce from **Unity reset-to-start**, stop the existing stack first, then:

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
ros2 launch autodrive_roboracer mapping.launch.py mode:=localization \
  map_file:=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/mapping_20261025T032930Z/track_1792899689150760724 \
  initial_pose:='[0,0,0]'
```

An optional `target_speed:=0.6` launch override supports a slow verification run;
omitting it uses `config/mapping_controller.yaml` (currently 1.5 m/s). This argument
is an initialization override, not live parameter tuning. Runtime `ros2 param set`
does not rebuild the controller configuration; restart disabled after configuration
changes. Reconnect Unity and verify tracking before enabling:

```bash
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: false}'
```

Final checks: 88 unittest regressions passed, a clean package build passed, and focused
lint passed. TF ownership was also checked in recorded transport. Keep the raw failure
runs: they distinguish bad gyro gating, velocity-only fusion drift, copied-install
testing mistakes, and throttle/coasting tuning failures from the final validated run.

## Features 6-7: reproduce the corridor, optimized line, and images offline

This stage does not require Unity to move or even be open. It reads a previously saved
map and generates geometric artifacts. It does **not** replace the active gap driver,
publish actuator commands, or imply that trajectory tracking has been validated.

### Dependencies and installed entry point

Verified in the current ROS Humble container:

```bash
apt-get update
apt-get install -y python3-scipy python3-skimage python3-matplotlib python3-yaml
python3 -m pip install -r /home/autodrive_devkit/src/autodrive_devkit/requirements_planning.txt
```

The Dockerfiles include these additions. OSQP is installed after the image's numerical
dependencies, avoiding an unnecessary NumPy/SciPy ABI upgrade. Rebuild using the isolated
`/tmp/mapping_ws` recipe above, then source its install. The new executable is `plan_track`.
As before, changing only source/PYTHONPATH does not establish that an installed ROS
entry point loads that source: rebuild before installed-command verification.

### Feature 6 independently: closed corridor and reference

Verified installed command (choose a **new** output directory):

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
MAP=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/mapping_20261025T032930Z/track_1792899689150760724.yaml
OUT=/home/autodrive_devkit/src/autodrive_devkit/diagnostics/corridor_$(date -u +%Y%m%dT%H%M%SZ)
ros2 run autodrive_roboracer plan_track --map "$MAP" --output "$OUT" --corridor-only
```

Expected: `corridor.png` shows one ordered loop inside the actual inner/outer walls;
green cross-sections stop at the corresponding boundaries. Magenta marks the periodic
seam. The separate reference route must pass footprint, steering and seam validation.
Open loops, multi-infield maps, disconnected major free components, or an unsafe/narrow
reference fail with `failure.json`. Small disconnected map artifacts are not used to
invent additional routes. Gray 205 from the trinary saver is always treated as unknown,
even when the saved YAML's threshold would classify it as free.

### Feature 7: minimum-curvature route and comparison images

Verified source command used for the final generated artifacts:

```bash
export PYTHONPATH=/home/autodrive_devkit/src/autodrive_devkit:$PYTHONPATH
python3 -m autodrive_roboracer.track_planning \
  --map "$MAP" \
  --config /home/autodrive_devkit/src/autodrive_devkit/config/track_planning.yaml \
  --output /home/autodrive_devkit/src/autodrive_devkit/diagnostics/planning_features_6_7/validated
```

That exact output already exists; use a fresh name when rerunning. After rebuilding,
the equivalent installed invocation is `ros2 run autodrive_roboracer plan_track` with
the same flags. `--counterclockwise` changes direction. Do not tune physical dimensions
or shrink uncertainty margins simply to make an infeasible map pass.

Final images under `diagnostics/planning_features_6_7/validated/`:

- `corridor.png`: correct topology, boundaries, ordered reference and width samples.
- `minimum_curvature.png`: orange optimized line, dashed cyan reference, full car outlines.
- `curvature.png`: spatial curvature and a shared-phase before/after plot with steering limit.

Expected final evidence in `report.json`: optimized true; objective reduction ~16.68%;
loop length 32.69 m; conservative body clearance >=0.19503 m; steering curvature below
1.73504 1/m; no self-intersection; zero periodic seam error. It is a validated local
geometric improvement, not a guarantee of the global optimum or minimum lap time.

The final path uses the assumed 0.40 m front / 0.12 m rear / 0.14 m half-width body,
plus safety and localization allowances. Plotted bodies are a sparse illustration;
actual validation used 1,959 route poses and roughly 560,000 filled-body sample points.
At a later tracking test, use localization against this same saved map and account for
real tracking error; this offline check does not replace that requirement.

### Export contract and failure handling

`corridor.npz` and `path.npz` use schema 1 and frame `map`. Both carry the source map
fingerprint. The path stores periodic control points/knots plus physical arc-length
samples, heading, and curvature. `path.csv` has five geometry columns and no speed.
Future planners can replace the geometric optimizer while retaining the corridor,
`PeriodicPath`, dense validator, and export contract for late-apex routes later.

Consumers should call `load_validated_path(file, grid, current_vehicle_config)` to check
the map/schema/frame and revalidate the actual current body and margins. Do not select
an output based solely on the presence of a filename. Failed runs remove partial path
exports and write `failure.json`; populated output directories are never overwritten.
If a QP fails, only an independently validated reference/last accepted curve can be
returned, and the report explicitly says whether a fallback was used.

Final automated verification: 102 tests passed, focused planning lint passed, package
build passed, and the installed corridor-only command ran successfully. These tests
cover analytic-curvature derivatives, solver failure, footprint obstacles, map ambiguity,
frame rotation, seam continuity and exported-path/map mismatch. Simulator route tracking
remains **unvalidated** and no speed profile exists yet; these are later features.


Runtime restart verified on this Windows installation (PowerShell):

```powershell
Start-Process "$env:LOCALAPPDATA\Programs\DockerDesktop\Docker Desktop.exe" -WindowStyle Hidden
# Wait until docker version reports a Server, then:
docker start roboracer-feature1-live
```

Container startup alone does not start the bridge. Source the workspace and launch the
mapping stack as above, then check Unity Connect. Current runtime installation is under
`AppData/Local/Programs/DockerDesktop`, not `C:/Program Files/Docker/Docker`.

For localization away from the start, pass a **known map-frame** pose:

```bash
ros2 launch autodrive_roboracer mapping.launch.py mode:=localization \
  map_file:=/path/to/track_PREFIX initial_pose:='[map_x,map_y,yaw_radians]'
```

Replace the symbolic values with finite numbers. A pose captured from the previous
SLAM session is valid evidence; simulator ground truth is not used to seed localization.
Humble 2.6.10 localization rejected start-at-first-node/dock during testing, so the
launch uses the given-pose API (default `[0,0,0]` for reset-to-start).

## Real-time NMPC on the saved racing line (2026-10-25)

Verified environment: existing `roboracer-feature1-live` container, Humble, staged
workspace `/tmp/mapping_ws`, mounted source `/home/autodrive_devkit/src/autodrive_devkit`.
Install numerical dependencies once per fresh image/container, then build the package:

```bash
python3 -m pip install -r /home/autodrive_devkit/src/autodrive_devkit/requirements_planning.txt
python3 -m pip install -r /home/autodrive_devkit/src/autodrive_devkit/requirements_mpc.txt
```

CasADi and OSQP are also included in the updated Dockerfiles. Follow the staged build
instructions above after source changes: an old installed ROS console entry point can
otherwise import old code despite editing the mounted source. A container restart does
not rebuild it. Do not run two launch stacks or leave the mapping driver publishing
alongside NMPC; the bridge requires exactly one owner for both command axes.

After a simulator reset to the start, select **Autonomous**, start this stack in the
sourced container, and press **Connect** in Unity if needed:

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=/home/autodrive_devkit/src/autodrive_devkit
ros2 launch autodrive_roboracer nmpc.launch.py \
  map_file:="$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724" \
  path_file:="$base/diagnostics/planning_features_6_7/validated/path.npz" \
  initial_pose:='[0.0,0.0,0.0]' target_speed:=0.6 \
  output_dir:="$base/diagnostics/nmpc_manual"
```

Verified: this loads the saved graph and geometry, starts one localization instance,
one EKF/local scan-odometry pipeline, and one NMPC controller. **Driving starts disabled**.
The path and speed envelope are prepared once; there is no online geometric re-planner.
`target_speed` is a pace ceiling, not the commanded speed in every corner.

In another sourced container shell, inspect `/nmpc/status` and `/mapping_session/status`.
Wait for `solver_ready: true` and valid stationary localization. For a bounded recorded
test (verified command; use a new output directory each time):

```bash
python3 "$base/scripts/validate_mapping.py" "$base/diagnostics/nmpc_test_001" \
  --controller nmpc --seconds 70 --stop-after-lap --max-speed 1.0
```

The helper arms the controller, records raw sensors/control/TF and an independent
evaluation trace, then disables and records five seconds of coasting. Its lap counter
gate is an evaluation aid, not a guaranteed full-route proof when starting mid-track.
For manual operation the exact services are:

```bash
ros2 service call /nmpc/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /nmpc/enable std_srvs/srv/SetBool '{data: false}'
```

Disabling requests zero throttle/coasting, not a proven active emergency brake. Keep
Unity Reset available. A reset/epoch change requires a correctly seeded localization
restart before re-enabling. Prefer a whole-container restart while stopped to clear
all controlled child processes; an interrupted background launch can leave children.

After the drive is disabled, generate review images/metrics (verified):

```bash
python3 "$base/scripts/plot_nmpc.py" \
  "$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724.yaml" \
  "$base/diagnostics/planning_features_6_7/validated/path.npz" \
  "$base/diagnostics/nmpc_test_001"
```

Output includes `actual_vs_planned.png`, `right_turn_tracking.png`, `tracking.png`,
`speed_profile.png`, and `tracking_report.json`. Ground truth is plotted separately
using one fixed initial-pose alignment, never a fitted full-trajectory transform.
Localized and actual-travel error metrics are separate. Ground truth enters only this
evaluator, never the controller. Controller JSONL logs include solve/prepare/QP times,
failed input/reference snapshots, failure category and constraint/clearance evidence.

For a non-actuating numerical timing test after the car is disabled:

```bash
PYTHONPATH="$base:$PYTHONPATH" python3 "$base/scripts/benchmark_mpc.py" \
  "$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724.yaml" \
  "$base/diagnostics/planning_features_6_7/validated/path.npz" \
  "$base/diagnostics/nmpc_benchmark"
```

Do not run numerical regression suites, plotting, builds or parallel optimizer benches
during a driving timing test. On this host a concurrent regression run increased RTI
solves from roughly 25 ms median to 112/69/57 ms for three consecutive updates and
correctly latched a deadline stop. The final hard limit is 80 ms with a 30 ms expected
solve-time prediction; the nominal 20 Hz timer is not a hard real-time guarantee on
Windows/Docker. Use an isolated ROS domain for transport tests:
`ROS_DOMAIN_ID=82`; preserve the sourced ROS `PYTHONPATH` when prepending mounted source.

Runtime solver is CasADi model/Jacobians plus one OSQP SQP iteration. The slower IPOPT
implementation is retained offline and is **not** another concurrent online solver.
The 0.15 s steering command/feedback transport delay is separate from solve time.
Normalized commands and angle feedback have distinct conversion factors in `nmpc.yaml`.

Unity crash observed during a disabled-controller restart: Windows Application event
1000 reports native `GameAssembly.dll`, exception `0xc0000005`, at 2026-10-25 00:50 local.
This identifies the crashing module, not its root cause. Player log location:
`%USERPROFILE%/AppData/LocalLow/AutoDRIVE Ecosystem/AutoDRIVE Simulator/Player.log`.
Crash artifacts are under `%TEMP%/AutoDRIVE Ecosystem/AutoDRIVE Simulator/Crashes/`.
The user reopened Unity and connected successfully; do not attribute the crash to a
Python exception without additional evidence. Controller remained disabled on restart.

### Recorded pace trials on an existing path

Verified tools, still an experimental tuning protocol. Keep the bridge in saved-map
localization mode; do not run a mapping SLAM process or recompute the line per tick.
The path file is loaded/validated once when the controller starts. Pace changes only
rebuild its speed envelope. Run all numerical tests/builds before arming the car.

To replace only the driver while preserving localization, identify its explicit PID
with `ps -eo pid,args`, then use the helper below. It disables the old driver, verifies
its executable, waits for exit, and starts the replacement disabled. Replace `PID`,
`CONFIG`, and `OUTPUT` with the actual values for the trial. Sourced ROS environment
and the staging install are required. On a checkout containing CRLF shell files, use
`tr -d '\r'` to write an LF copy in `/tmp` before executing the helper.

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=/home/autodrive_devkit/src/autodrive_devkit
map="$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724"
path="$base/diagnostics/planning_features_6_7/validated/path.npz"
tr -d '\r' < "$base/scripts/restart_racing_controller.sh" > /tmp/restart_racing_controller.sh
bash /tmp/restart_racing_controller.sh PID CONFIG OUTPUT "$map" "$path"
```

Reset Unity to the start and select Autonomous before a clean trial. Press Connect
if the bridge was restarted. Use new output directories for each recording. In two
container shells with the same sourced environment:

```bash
# Shell A: observes an armed driver; never arms or publishes driving commands.
python3 "$base/scripts/ramp_pace.py" "$base/diagnostics/TRIAL_ladder" \
  --maximum 6 --laps-per-stage 2 --seconds 400

# Shell B: records raw topics/evaluation, arms, and disables on completion/fault.
python3 "$base/scripts/validate_mapping.py" "$base/diagnostics/TRIAL_drive" \
  --controller nmpc --seconds 400 --max-speed 7
```

The ladder stops on unhealthy tracking and changes pace by at most 0.5 m/s, after
lap and distance gates. The numbers above are experiment limits, not demonstrated
vehicle performance. Preserve the trial YAML and controller JSONL with each run.
Report consecutive rolling lap times; the first Unity lap includes standing time.

Current-time EKF prediction plus lagged-measurement smoothing is enabled in
`config/local_odometry_ekf.yaml`. The isolated latency regression passes; a stationary
live probe after deployment measured about 31 Hz output, 3.5 ms median header age,
and 6.9 ms p90 age. This does not establish latency under racing load.
Latest complete automated run: **133 passed**, using the following command while
the car was disabled:

```bash
ROS_DOMAIN_ID=82 PYTHONPATH="$base:$PYTHONPATH" python3 -m pytest -q "$base/test" \
  --ignore="$base/test/test_copyright.py" --ignore="$base/test/test_flake8.py" \
  --ignore="$base/test/test_pep257.py"
```

### Pure pursuit and fast saved-map localization comparison

Verified in the running simulator as individually started components: pure pursuit,
scan-to-map localization, EKF odometry and the exclusive bridge. A 2 m/s stage produced
a 15.1385 s simulator rolling lap. The 2.5 m/s attempt failed and is not a validated
setting. The additional `state_source=map_pose` coherent observer below is replay-tested;
its fresh-launch simulator gate is still pending. Original path/clearance are unchanged.

After the build procedure above, this is the complete startup command to verify next:

```bash
source /opt/ros/humble/setup.bash
source /tmp/mapping_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=/home/autodrive_devkit/src/autodrive_devkit
ros2 launch autodrive_roboracer nmpc.launch.py \
  localization_backend:=scan_to_map \
  map_file:="$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724" \
  path_file:="$base/diagnostics/planning_features_6_7/validated/path.npz" \
  controller_config:="$base/config/racing_pure_pursuit.yaml" \
  encoder_calibration_file:="$base/config/encoder_calibration.json" \
  initial_pose:='[0.0,0.0,0.0]' target_speed:=1.5 \
  output_dir:="$base/diagnostics/pure_pursuit_session"
```

Start Unity at the reset start position in Autonomous mode and press **Connect**.
Reset can disconnect Unity even when the bridge has not restarted; check actual sensor
arrival rather than assuming Reset preserves the connection. The node starts disabled.
Its legacy name and `/nmpc/enable` service remain for compatibility; status explicitly
reports `tracking_backend=pure_pursuit`, and no optimizer worker is created. Do not run
another driving node concurrently. Only the selected localizer publishes map-to-odom.
`localization_backend=slam_toolbox` retains the original localization comparison.

The calibration seed is explicitly LiDAR-derived and checked for finite scale and
<=5% relative spread. It permits stationary wheel-speed startup; accepted new straight
motion continues refining it. A new process with no saved/configured conversion cannot
publish calibrated wheel speed until it has observed sufficient motion. Never resolve
that by guessing radians, wheel radius or gear ratio.

Before enabling, check `/local_odometry/status`, `/map_localization/status`,
`/mapping_session/status` and `/nmpc/status`. Expected: valid recent matches, fresh wheel
and steering history, `state_source=map_pose`, no fault, one actuator publisher pair,
and no simultaneous SLAM Toolbox localization process. Map-match `valid` describes
the latest correction; `tracking_valid` permits holding a recent accepted correction
only within the 0.3 s sensor-age bound. Missing matches do not renew that bound.

Use new output directories for each evaluation. For the initial fixed-pace test:

```bash
# Shell A: observe; two crossings plus sufficient distance are required at the ceiling.
python3 "$base/scripts/ramp_pace.py" "$base/diagnostics/coherent_ladder" \
  --maximum 1.5 --laps-per-stage 2 --seconds 110

# Shell B: record, enable, and disable after the experiment stops.
python3 "$base/scripts/validate_mapping.py" "$base/diagnostics/coherent_drive" \
  --controller nmpc --seconds 110 --max-speed 2.2
```

The evaluator now records `/map_localization/status` and raw timestamped `/pose` as
well as TF, wheel/scan odometry and simulator ground truth for evaluation only. Its
observer TF-composed pose is distinct from the controller's `estimated_map_pose`;
plots prefer the latter when present. Never use a controller's timing field alone
as proof that physical sensor updates or lap time are correct.

For recorded diagnostics while disabled:

```bash
PYTHONPATH="$base:$PYTHONPATH" python3 "$base/scripts/audit_coherent_state.py" \
  RECORDING_DIRECTORY CONTROLLER_CONFIG OUTPUT_DIRECTORY
PYTHONPATH="$base:$PYTHONPATH" python3 "$base/scripts/audit_map_localization.py" \
  BAG_DIRECTORY MAP_YAML MAP_ORIGIN_EVALUATION_JSONL OUTPUT_DIRECTORY
```

The map audit uses a fixed original map-origin alignment, which can include map-frame
calibration/deformation error. The coherent-state audit uses later scan-map poses only
as scoring targets, never future inputs to the predictor. Neither is independent proof
of high-speed vehicle dynamics. Runtime grip/tire values remain priors.

An attempted pure-pursuit actuation preview worsened numerical tracking and was removed.
The steering cap is still 0.35 rad (about 0.729 normalized at gain 0.48); in the failed
2.5 m/s corner the largest request was 0.304 rad, with no angle or rate saturation.

#### Replay the repeated-scan failure without driving (verified)

Run only with the controller disabled, inside the sourced container with BLAS
thread counts set to 1. The speed argument is an alternative ICP seed for a
controlled comparison, not a ground-truth input to the running stack:

```bash
python3 "$base/scripts/audit_scan_pair.py" \
  "$base/diagnostics/pace_pure_20261025T134840Z/drive_raw_prior_v2/bag" \
  "$base/diagnostics/pace_pure_20261025T134840Z/drive_raw_prior_v2/scan_pair_audit.json" \
  --start 1792944850.3 --end 1792944850.8 --speed 2.8
```

At stamp 1792944850.552, the zero-motion seed rejects the scan, while the moving
seed accepts approximately 0.381 m displacement. Production now obtains this seed
from calibrated, timestamp-bracketed encoders, and retains all ICP/map gates.

After physically resetting Unity, reset `/local_odometry/reset` and restart any
in-place map localizer whose `initial_pose` was set to a position elsewhere on the
track. Use `[0.0,0.0,0.0]` for the saved map's reset start. A restored encoder seed
is required if the frontend process itself is replaced and stationary startup is
expected. Merely restarting processes does not prove valid sensor transport.

The bounded evaluator now waits up to 15 s for stationary map tracking, collision
telemetry and odometry before arming. If this times out, inspect connection and
sensor health; it does not silently authorize driving from a rolling/stale state.

Latest verified live evidence is in `pace_pure_20261025T134840Z`: `drive_wheel_prior`
(seven crossings), `drive_guarded_learning` (ten crossings, completed 4 m/s stage),
and `drive_high_pace` (stopped on map-innovation rejection). All three had zero
collision increments; speed-stage completion includes brief pauses and does not
establish a continuous 4 m/s race profile. The controller is disabled at handoff.
Current in-place map-localizer seed is away from the reset start, so replace it with
initial_pose [0,0,0] after the next physical Reset. Preserve the connected bridge.
Functional suite: 165 passed; targeted changed-module style check and colcon build
passed. Full copyright/pep257/style-template suites are not claimed passing.

At the final checkpoint, experimental frontend/localizer PIDs 5028/5051 were stopped
following rollback. The bridge and disarmed controller remain, but sensor odometry
and map-localizer components need restart before the next drive. Do not reuse those
old PIDs. Start the retained build with the documented fresh-start localization
workflow after physically resetting Unity. No ramp/validation script remains running.

## Physics-time racing workflow (latest verified clock mode)

Do not mix wall-stamped sensor nodes with this workflow. Stop the old bridge, EKF,
frontend, localizer, session monitor and controller before changing clock mode; verify
processes actually exited so no second command/map/odom owner starts. Keep normal
command expiry on real wall time. The full launch ties every non-bridge node to the
same /clock automatically; the bridge itself keeps a real-time command gate.

Inside the sourced ROS container (base is the bind-mounted package directory):

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=/home/autodrive_devkit/src/autodrive_devkit
ros2 launch autodrive_roboracer nmpc.launch.py \
  use_simulator_clock:=true localization_backend:=scan_to_map \
  map_file:="$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724" \
  path_file:="$base/diagnostics/planning_features_6_7/validated/path.npz" \
  controller_config:="$base/diagnostics/pace_sim_time_20261026T001923Z/controller_identified.yaml" \
  encoder_calibration_file:="$base/config/encoder_calibration.json" \
  initial_pose:='[0.0,0.0,0.0]' output_dir:="$base/diagnostics/NEW_UNIQUE_SESSION"
```

Verified startup: original /clock publisher main-scope error fixed before any drive;
subsequent SDK connection, stationary tracking, and short physical-speed check passed.
This complete-clock launch was used live. Its identified servo profile is experimental
until the recorded high-speed gates below pass; it is not the old default race profile.
If Unity shows Disconnected after bridge replacement, manually press Connect. A bridge
port listener is not sensor-transport proof. The earlier user-provided Windows simulator
command (`"AutoDRIVE Simulator.exe" -force-d3d11) remains the Unity startup command.

For recorded driving, use physical-time bag receipt stamps:

```bash
python3 "$base/scripts/validate_mapping.py" "$base/diagnostics/UNIQUE_TEST" \
  --controller nmpc --simulation-time --seconds 60 --max-speed 3
python3 "$base/scripts/audit_timebase.py" "$base/diagnostics/UNIQUE_TEST"
```

The evaluator's duration is wall time; its bag uses `ros2 bag record --use-sim-time`
and includes /clock. Headings, wheel velocity, observer integration, controller dt and
servo delay now share simulation seconds. Status/heartbeat/connection supervision
use steady wall time. The short verified speed check had speedometer/encoder ratio
p10/p50/p90 = 0.9866/1.0106/1.0251; speedometer is not subscribed by the driver.

A controller-only restart must retain **use_sim_time: true** in its actual parameter
file, since it does not inherit the launch's override. The live identified YAML has it.
Never run numerical identification/plots/tests while a driving trial is active.

Sensor-only identification after disabling driving:

```bash
python3 "$base/scripts/identify_servo.py" BAG OUTPUT.json
python3 "$base/scripts/identify_understeer.py" BAG OUTPUT.json
python3 "$base/scripts/audit_lidar_timing.py" BAG OUTPUT.json
```

Servo fit from the physical-clock ten-crossing recording: delay 0.065 s, time constant
0.03 s, effective command gain 0.48*1.05717097245. Held-out steering RMS 0.01065 ->
0.00498 rad. Understeer coefficient and LiDAR timestamp offset did not pass improvement
gates and were not applied. These fits do not identify peak friction. Future resets
with unchanged lap/collision counts still require the explicit odometry reset service;
completed-lap/collision rollback already triggers that reset automatically. A full
restart after physical Reset is the reproducible clean-start procedure.

## 2026-10-26 steering timestamp investigation

The latest experiment uses `config/racing_tracking.yaml`, with instantaneous yaw
feedback **disabled** and the original speed envelope/lookahead restored. The
braking candidate and oscillating feedback candidate are rejected; their YAML files
are evidence under `diagnostics/pace_sim_time_20261026T001923Z/`, not startup defaults.

The bridge now publishes `/autodrive/roboracer_1/steering_state` as `JointState`, with
name `steering`, raw feedback angle `position[0]`, frame `roboracer_1`, and the same
physical packet timestamp as the other sensors. The legacy `Float32` topic remains.
The tracker queues stamped feedback that arrives before `/clock` and consumes it
when that physical time becomes current. Once stamped feedback has been seen, it
does not mix receipt-stamped legacy measurements into its history.

A full stack restart was required because replacing the physics-clock publisher
starts a new clock epoch. Do not leave old odometry, EKF, localization or controller
processes alive alongside a new clock publisher. Current live session is always
recorded by `/tmp/pace_run_dir` in `roboracer-feature1-live`.

Verified startup for the measurement profile, from a physically reset Unity start,
inside the sourced container (replace `root` with a new persistent directory):

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
base=/home/autodrive_devkit/src/autodrive_devkit
ros2 launch autodrive_roboracer nmpc.launch.py \
  use_simulator_clock:=true localization_backend:=scan_to_map \
  map_file:="$base/diagnostics/mapping_20261025T032930Z/track_1792899689150760724" \
  path_file:="$base/diagnostics/planning_features_6_7/validated/path.npz" \
  controller_config:="$base/config/racing_tracking.yaml" \
  encoder_calibration_file:="$base/config/encoder_calibration.json" \
  initial_pose:='[0.0,0.0,0.0]' output_dir:="$root"
```

Press **Connect** in Unity after the bridge listens on 4567. Autonomous selected
alone does not connect it. The driver starts disabled. New `validate_mapping.py`
recordings include `steering_state` automatically. Example measurement run:

```bash
python3 "$base/scripts/validate_mapping.py" "$root/drive_stamped_baseline" \
  --controller nmpc --simulation-time --seconds 150 --max-speed 4.3 \
  --stop-after-lap --laps 3 --after-lap-distance 2
```

After the observer exits and the vehicle is stopped, fit steering timing:

```bash
python3 "$base/scripts/identify_servo.py" "$root/drive_stamped_baseline/bag" \
  "$root/stamped_servo_audit.json"
```

The fit reports acquisition-header timing separately from old receipt-only timing.
A receipt-only recording cannot produce an accepted new calibration. Inspect
held-out error and live tracking before changing the configured preview. Never run
calibration fits, plotting, builds or test suites while the driver is enabled.

### Duplicate physical-time callback fix

A recorded duplicate callback at stamp 1256.9500 s changed throttle 0.161114 → 0.0
and reset the speed PI's internal reference. The tracker now skips duplicate time
without advancing either controller or invalidating the existing heartbeat lease.
A reversed clock still latches a stop. Inspect `control_dt_s`,
`duplicate_physics_ticks`, `speed_loop_reference_m_s` and the outer `reference_m_s`
in `/nmpc/status` and controller JSONL. The first live retest had no moving throttle
cuts before the last-bend failure; a faster clean lap remains unvalidated.

The current controller YAML is `config/racing_tracking.yaml`. Multiplier tests use
`geometric_feedforward_multiplier: 1.05` or `1.1`, `geometric_yaw_feedback_gain: 0.0`,
and the unchanged speed envelope. The multiplier affects only saved-path curvature,
not straight-line feedback. Non-pace configuration changes require restarting the
disabled controller; the restart helper now copies the exact source YAML into
`OUTPUT/controller_config.yaml` and starts from that immutable copy. It preserves
odometry/localization and the connected bridge.

The observer now waits for the controller's `input_ready` field before arming;
update both the package and observer script together. A new controller can see
odometry before its first half-second health publication. Do not treat a rejected
startup arm as vehicle motion or request a physical reset unless the car moved.

### Actual Windows build and read-only vehicle configuration inspection

Verified running executable:
`C:\Users\alexr\Downloads\autodrive_simulator_practice_windows\autodrive_simulator\AutoDRIVE Simulator.exe`.
The repository's Linux binary is not the running process. Its `Data/level0` contains
four enabled named WheelColliders. An optional isolated Windows tooling install
was used to read serialized settings; no Unity build or ROS dependency was changed:

```powershell
$assetToolsDirectory = Join-Path $env:TEMP 'roboracer-asset-inspect'
python -m pip install --target $assetToolsDirectory UnityPy
$env:PYTHONPATH = $assetToolsDirectory
$simProcess = Get-CimInstance Win32_Process -Filter "Name = 'AutoDRIVE Simulator.exe'"
$simDirectory = Split-Path -Parent $simProcess.ExecutablePath
python autodrive_devkit/scripts/inspect_unity_vehicle.py "$simDirectory" "$outputJson"
```

Use a fresh task shell for that temporary `PYTHONPATH`; it is not a ROS runtime
setting. The report is serialized configuration, not a live per-wheel slip sensor.
For the failed recorded turn, after disabling/stopping the car:

```bash
python3 "$base/scripts/audit_turn_failure.py" "$root/drive_ff110"
```

This writes a plot and JSON comparing applied feedback, IMU, independently recorded
Unity heading and speed, commands and the first body-clearance stop. Ground truth
is evaluation-only. Collision-counter receipt timestamps do not establish exact
contact onset. The current retained source YAML has reverted to 4 m/s / 1.0
feedforward; the stopped 1.1 runtime must be replaced before another drive.

### Racing calibration policy (verified 2026-10-26)

Use `config/racing_grip_profile.yaml` for the retained grip-aware comparison. Earlier
4 m/s or feedforward multiplier checkpoints above are historical. The racing launch
(`controller:=nmpc`, currently pure-pursuit tracking backend) now passes
`refine_encoder_scale:=false`; mapping keeps refinement enabled. A direct frontend
restart must supply the same policy explicitly:

```bash
ros2 run autodrive_roboracer local_odometry_node --ros-args \
  -p use_sim_time:=true -p refine_encoder_scale:=false \
  -p encoder_calibration_file:="$base/config/encoder_calibration.json" \
  -p output_dir:="$root/frozen_frontend"
```

This is a replacement command, not an additional frontend. Disarm the driver,
terminate the explicitly verified old frontend PID and wait for its exit first.
Reset Unity to the start before resetting the odometry origin. Keep the bridge
connected. Then call `/local_odometry/reset` (std_srvs/srv/Trigger); verify epoch,
reset_pending=false and stationary map matching before arming. Confirm status shows
meters_per_encoder_unit=0.060904365472696495 and encoder_refinement_enabled=false.
A racing frontend without a saved or explicit scale deliberately refuses to start.
Changing calibration or resetting origin while driving is not an experiment.

Verified runtime frontend: `$root/frozen_frontend/frontend.log`; fixed-calibration
baseline recording: `$root/drive_frozen_baseline` (five crossings, zero collisions).
Do not run tests, builds, offline planning, fits or plots during a live drive.

### Paused for a different track

The final fixed-calibration candidate completed eight crossings with zero collisions
and no controller faults, best 7.426600 s. Driver was disarmed and stationary at the
user's stop request. Bridge remains running; no further pace trials should auto-start.
For the next track, create a new recording/map directory, remap, validate closure and
relocalization, and regenerate corridor/path before enabling saved-path tracking.
The current map and `planning_lap_time_v5_rate075/path.npz` belong to the old track.
Do not reuse their localization origin on the replacement track. Preserve recordings
for comparison; generated diagnostics remain ignored by Git.

### Confirmed Karto maximum-edge defect and isolated overlay (2026-10-26)

The native regression `scripts/test_karto_raster_edges.cpp` constructs ideal parallel
wall scans directly in Karto. It needs no ROS graph, TF, odometry or controller.
Installed SLAM Toolbox 2.6.10 produces 0 positive-wall occupied cells and 122 negative;
a source-only inclusive-dimensions patch produces 122/122. Original output dimensions
405x56 become 406x57. This proves a raster defect independently of vehicle behavior.
Do not substitute lower scan agreement or invented occupied borders for the fix.

Docker currently cannot reach GitHub, so source was fetched on the Windows host:

```powershell
$slamArchive = Join-Path $env:TEMP 'roboracer-slam-toolbox-2.6.10.tar.gz'
Invoke-WebRequest -Uri 'https://codeload.github.com/SteveMacenski/slam_toolbox/tar.gz/refs/tags/2.6.10' -OutFile $slamArchive
Get-FileHash -Algorithm SHA256 -LiteralPath $slamArchive
docker cp $slamArchive roboracer-feature1-live:/tmp/slam-toolbox-2.6.10.tar.gz
```

Verified archive SHA256:
`1a69a6db1473e4c2cabe34e3fd38186fcde3f5bacf00e5e9fcfa0b6b43263303`.
For a new container, extract to a new empty source folder and build while stationary:

```bash
source /opt/ros/humble/setup.bash
base=/home/autodrive_devkit/src/autodrive_devkit
mkdir -p /tmp/slam_edge_ws/src/slam_toolbox
tar -xzf /tmp/slam-toolbox-2.6.10.tar.gz --strip-components=1 -C /tmp/slam_edge_ws/src/slam_toolbox
python3 "$base/scripts/patch_karto_bounds.py" /tmp/slam_edge_ws/src/slam_toolbox
cd /tmp/slam_edge_ws
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
colcon build --packages-select slam_toolbox --executor sequential --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
```

Verified build took 3 min 43 s. Installed system package is unchanged. This older
colcon does not support `--allow-overriding`. Source the Devkit setup first, then the
patched SLAM `install/local_setup.bash`; check `ros2 pkg prefix slam_toolbox` resolves
to `/tmp/slam_edge_ws/install/slam_toolbox`. The single-invocation wrapper does this
and refuses to run if the overlay is absent. Normal handoff needs no additional
commands, bridge restart or physical reset. Temporary bootstrap without full map
agreement was removed after confirming the raster defect; full stationary agreement
is required again. A fresh container needs the overlay build restored first.

### Sharp-turn mapping preview

Normal mapping uses the retained gap follower on straights. Sharp openings activate
full-scan gap selection plus 13 bicycle-arc footprint checks, using the unchanged
0.52 rad steering limit. The speed PI uses free distance along the chosen curve.
It must begin turning before reaching a wall; no forward-only controller can recover
from every stopped pose. A synthetic mirrored 120/150-degree suite and live first
hairpin test passed; overall map/handoff validation remains separate. The first live
hairpin traversal had zero collisions and scan/map agreement 1.0.
