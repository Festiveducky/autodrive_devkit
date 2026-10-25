# Racing implementation progress

Last updated: 2026-10-25. Read this file and `SIMULATOR_RUNBOOK.md` before continuing.

## Working agreement and architecture

The user authorized integrating **Features 3-5 together** on 2026-10-24, replacing the
old driving entry point. Complete and test odometry, slow measured-speed exploration,
and active mapping/saved-map localization together. On October 25 the user additionally
authorized **Features 6-7 together**, with map/corridor/line images for joint review.
The user subsequently authorized implementing the dynamic NMPC tracker now, including
the speed envelope and supporting actuator calibration from Features 8-10. Feature 11
remains out of scope. Preserve unrelated working-tree changes. A build is not simulator
validation; record partial results and remaining gates explicitly.

Selected architecture: **sensor-based LiDAR SLAM -> minimum-curvature geometric path ->
learned feasible speed profile -> dynamic nonlinear MPC**. Simulator world pose is for
evaluation, not localization. Keep corridor, geometric path, and timed trajectory
interfaces separate so a later late-apex/minimum-time planner can replace the geometry
stage. Minimum curvature is a geometric objective, not proof of minimum lap time.

| # | Feature | Implemented | Automated checks | Simulator validated | Gate / next evidence |
|---|---|---|---|---|---|
| 1 | Passive sensor diagnostics and recording | Yes | 20 numerical tests + 1 ROS transport test; package build; focused lint | Yes, with user's Windows simulator/manual driving | Validated; passive diagnostics retained |
| 2 | Bridge command watchdog and exclusive command ownership | Yes | 16 core tests + ROS transport test; build/lint; 58 regressions total | Yes | Validated; integrated owner is /mapping_controller |
| 3 | Encoder/LiDAR/IMU local odometry and TF ownership | Yes | 88 total regressions; numerical + ROS transport | Yes; full-lap and replay evidence below | Correct scale/signs and one TF chain; high-speed deskew remains future work |
| 4 | Measured-speed mapping with existing gap steering | Yes | Speed-loop, delayed fast/slow plants, ROS stale/reset checks | Yes; tighter lap, 1.57 m/s peak, no collisions | User settings: speed, throttle cap, wall clearance; no experimental arc planner |
| 5 | SLAM Toolbox mapping, saving, localization | Yes | Build/lint, held-correction ROS regression, saved artifact checks | Yes; full loop saved and reloaded; localized drive passed | Review map/corridor and dense footprint before later racing stages |
| 6 | Ordered track corridor and footprint clearance | Yes | 102 regressions total; standalone corridor command, build/lint | Saved-map overlay and geometry validated; route not driven | Review corridor image and assumed body/uncertainty dimensions |
| 7 | Iterative-QP minimum-curvature path | Yes | Objective/Jacobian, safety/fallback, export/reload checks | Saved-map footprint/steering/seam validated; tracking remains future work | Review orange-line/curvature images; no racing speed profile yet |
| 8 | Actuator and dynamic bicycle/tire identification | Partial: steering feedback calibration; tires/friction retain priors | Held-out steering fit improves yaw prediction | Low-speed sensor evidence; no tire/friction identification | Dynamic parameters are explicitly priors, not measured grip |
| 9 | Periodic velocity planning | Yes, conservative limits | Periodic braking/acceleration and combined-grip tests | Under NMPC evaluation | Faster profiles require measured stopping/grip limits |
| 10 | Dynamic NMPC with CasADi/OSQP real-time iteration | Yes, supervisor and isolated worker | Model, solver, input and deadline tests | Partial laps only; see current evidence below | A complete clean lap is required before raising the default pace |
| 11 | Automatic stage gates and progressive learning | No | Pending | Pending | Evidence-based transitions and rollback to validated pace |

## Feature 1: what is implemented

`sensor_diagnostics_node` is a passive subscriber with no actuator publishers. It observes
LiDAR, IMU, left/right encoders, throttle/steering feedback, lap count, current/last/best
lap time, and collision count. Optional `include_ground_truth:=true` adds simulator
odometry explicitly labeled `simulator_ground_truth_evaluation_only`.

The ROS-independent measurement core reports per-stream publication frequency, receipt
age, header stamp/delta/age, frame ID, cumulative invalid-message count, repeated stamps,
and timestamp reversals. It also reports scan geometry and range categories, raw encoder
position/change/rate, IMU quaternion/angular velocity/acceleration, and scalar telemetry.

Every report is flushed as strict JSONL; nonfinite measurements become `null`, not
nonstandard JSON `NaN`/`Infinity`. LiDAR no-returns have their own count. Logs have unique
UTC filenames, schema version, a session-start record, periodic diagnostic reports, and a
session-end record on clean shutdown. Startup/file-write failures are visible errors.
The launch default writes into the host-mounted source tree under `diagnostics/`, which
is ignored by Git. Raw scans are recorded separately with rosbag2; JSONL is a diagnostic
summary, not a lossless replay format.

Live simulator discovery: `last_lap_time` and `best_lap_time` publish positive infinity
before a completed lap exists. These expected sentinels now appear as `value: null`,
`available: false`, `unavailable_reason: no_completed_lap`, with fresh stream health.
NaN, negative durations, and other unexpected nonfinite scalars remain invalid.

### Concepts and mathematics

**Why inspect sensors first?** A mapping error can come from wrong units, missing messages,
bad frame IDs, clock behavior, or geometry. A more advanced planner cannot correct those
input errors. This feature measures the inputs before trusting them as motion estimates.

**Observed rate.** For N callback receipts at monotonic times t_1 through t_N:

```text
f_observed = (N - 1) / (t_N - t_1)
```

There are N-1 intervals between N messages. For receipts at 0.0, 0.1, ..., 0.4 seconds,
the result is 4 / 0.4 = 10 Hz. Use the most recent 120 arrivals, with fewer during startup.
One receipt or a zero-duration window gives `null`, not an invented rate. After a gap
longer than the stale timeout, discard the old rate window so recovery does not mix old
and new timing. The rate of a stale stream remains a historical rate, not current flow.

The bridge publishes sensor messages when it processes simulator packets. Its publication
frequency can differ from LiDAR's advertised `1 / scan_time`; repeated publication does
not prove that physical sensor data was independently refreshed. Stationary equal values
also do not prove a sensor is frozen.

**Freshness uses a monotonic clock:**

```text
receipt_age = monotonic_now - last_receipt
```

A monotonic clock measures elapsed time without wall-clock corrections. Status is
`missing` before any receipt, `stale` after the timeout (default 0.5 s), `invalid` for a
fresh message with validity issues, otherwise `fresh`. Receipt-based freshness does
not establish measurement acquisition time or physical correctness.

**Header timing uses the ROS clock separately:**

```text
header_dt  = (current_header_ns - previous_header_ns) / 1e9
header_age = (ros_now_ns - header_ns) / 1e9
```

Do not subtract a ROS stamp from a monotonic receipt timestamp: they have different
origins. A negative header delta is a reversal event; equal stamps are counted. Header
age assumes a common ROS time domain and can be negative when clocks disagree. In the
current bridge stamps are created on receipt using the ROS clock, not an original
simulator acquisition timestamp. Scalar `Float32`/`Int32` messages have no header, so
their header fields are `null`. Feature 1 does not change bridge timing or TF behavior.

**LiDAR validation.** Beam i should have angle `angle_min + i * angle_increment`.
The last beam should agree with `angle_max` to within about one beam; this tolerates
the bridge's rounded angular metadata and both 1080/1081 beam layouts. Finite readings
inside `[range_min, range_max]` count as returns. Positive infinity means no return
inside range. NaN, negative infinity, and out-of-range finite values are invalid evidence.
An all-infinity scan is not automatically malformed, and infinity is not a wall at 10 m.

**Encoder differences.** This feature computes only:

```text
delta_raw = current_position_raw - previous_position_raw
rate_raw_per_s = delta_raw / receipt_dt
```

Once wheel angle units and any gearing are verified, a later odometry feature can use:

```text
v ~= R * (delta_theta_left + delta_theta_right) / (2 * delta_t)
```

Each wheel travels arc length `R * delta_theta`; the axle's forward displacement is
approximately the average of the left/right distances. Multiplying encoder angle by
the wrong gear ratio directly scales the estimated distance. This node deliberately
does not convert raw values to m/s, unwrap angles, infer gearing, or silently assume a
wheel radius. Invalid samples, stale gaps, header reversals, and reset evidence break
the derivative baseline; the next delta is `null` rather than a false speed spike.

**IMU validity.** A normalized orientation quaternion has
`sqrt(qx^2 + qy^2 + qz^2 + qw^2) ~= 1`; deviations greater than 0.05 are flagged.
The node reports finite angular velocity and acceleration and honors the ROS IMU
unavailable-field covariance marker `-1`. Acceleration is raw: gravity, sensor axes,
and mounting offsets need investigation before interpreting it as tire acceleration.

**Reset evidence is not a reset oracle.** Decreasing lap/collision counters or a
previously nonzero last-lap time becoming zero generate `simulator_reset_candidate`.
Normal current-lap-time rollover does not. A header reversal is recorded independently.
The bridge uses wall-clock stamps, so a simulator reset need not reverse those stamps.
A reset at an already-zero stationary state may be unobservable from these topics.
Candidates can also represent out-of-order packets; they are evidence to inspect, not
confirmed reset counts. Several signals belonging to one reset are coalesced where possible.

### Automated acceptance and evidence

- [x] 20 ROS-independent tests pass on host/container, including live-discovered lap sentinels.
- [x] Existing 20 gap-controller tests pass on host Python.
- [x] Real ROS synthetic transport test passes: all 11 streams received, fresh-to-stale
  transition, JSONL finalization, and no actuator-topic publishers owned by this node.
- [x] Package builds in an isolated ROS 2 Humble workspace; new console entry is registered.
- [x] rosbag2 recording command options inspected in the installed Humble runtime.
- [x] Full simulator acceptance below. Runtime experiments and their precise outcome are
  recorded in `SIMULATOR_RUNBOOK.md`; process startup alone is not a pass.
- [x] Final code builds in an isolated Humble workspace; focused flake8 checks pass.

### Simulator acceptance checklist

Follow the runbook; collect one JSONL and preferably one bag covering the sequence.

- [x] Stationary: all expected streams arrive from the Windows simulator after manual
  Connect. Initial measurements: about 17 Hz publication, 1081 LiDAR beams, 1035 finite
  returns, 46 no-returns, zero invalid ranges, zero actuator feedback. Rates are observed
  transport rates, not assumed sensor refresh rates. Lap-time infinity sentinels handled.
- [x] Manual straight: both encoder positions increase during forward motion. Raw scale
  remains unverified; the manual run also includes collisions and faster driving.
- [x] Manual left/right turns: IMU yaw rates of both signs were recorded; examples
  -1.3522 and +0.9467 rad/s. These are sensor checks, not calibrated dynamics data.
- [x] Stationary disconnect: agent restarted its own bridge; reports became stale.
  User pressed Connect again, and streams recovered. No actuation commands were sent.
- [x] User reset after motion/history: after reconnect, lap count changed from 5 to 0;
  collision count and encoders returned to zero. One reset candidate was recorded.
  Encoder derivative baselines were reset rather than reporting a discontinuity as speed.
- [x] SIGINT finalizes readable JSONL with `session_end`; live bag metadata is readable.
- [x] Persistence verified from Windows after removing the isolated test container:
  synthetic JSONL and 195-message bag survived. The live 70,642-message bag was also
  verified from Windows; its bridge container is deliberately left running.

### Feature 1 completion evidence

Live files: `diagnostics/windows_live_20261024T205316Z/`. The raw bag contains **70,642
messages across 13 topics**, including 5,434 messages on each sensor/telemetry stream
and `/tf`, over about 488 seconds. `/tf_static` was requested but had no publisher in
this bridge; sensor mounting transforms are currently broadcast on `/tf`.

The initial JSONL has 490 records and includes stationary, manual motion, disconnect,
recovery, and reset evidence. It predates the lap-sentinel fix. The separate
`corrected_diagnostics/` log has 7 records and verifies every stream fresh after reset,
with lap-time results explicitly unavailable. Both logs end cleanly. The raw bag retains
the original Float32 infinity values for inspection. `bag_info.txt` and
`evidence_summary.json` are stored alongside it.

Observed incoming gaps exceeded 0.5 seconds at times, causing legitimate receipt-gap
events and occasionally stale health. Publication frequency is therefore not guaranteed
40 Hz even though LiDAR advertises a 0.025 s scan time. Investigate timing/focus/transport
before choosing future control watchdogs; do not hide this by labeling all scans fresh.

At the end of Feature 1, recording stopped and files were finalized. The agent's bridge in
`roboracer-feature1-live` remains running on host port 4567 so the user's simulator can
stay connected. No new watchdog, localization, or driving behavior was added in Feature 1.

### Remaining uncertainties / exact next step

Encoder scale, wrapping/gearing, actual sensor refresh rate, IMU acceleration convention,
and model-specific reset visibility are unverified. No localization, mapping, vehicle
model, speed control, or MPC behavior is implemented by this feature.

Feature 1 was accepted for the next iteration by the user's explicit request to implement
Feature 2 and reuse the existing gap follower for live tests.

## Feature 2: bridge command watchdog and exclusive controller

### Implemented behavior

The bridge now passes every outgoing throttle/steering pair through `CommandSafety`.
Both values default to zero. Nonzero commands require all of the following:

1. Exactly one ROS publisher exists on each driving-command topic.
2. Both publishers belong to the same fully qualified ROS node name.
3. That node matches `command_owner` if an owner was configured.
4. Both commands are finite, inside [-1, 1], and younger than `command_timeout`.
5. Both commands were sent after the latest publisher-ownership transition.

The default timeout is **0.25 seconds**. Discovering another publisher, losing a
publisher, changing endpoint identities, receiving invalid/old data, timing out, or
disconnecting Unity invalidates both channels. Recovery requires a fresh valid pair;
old steering cannot be combined with a new throttle after a fault.

`/autodrive/roboracer_1/command_status` publishes JSON in `std_msgs/String` at a nominal
20 Hz. It reports the resolved owner, publisher counts, reason, command ages, and the
currently allowed normalized output pair. State changes are logged in the bridge.
The check runs again immediately before each Socket.IO response to Unity, not only in
the ROS timer. Existing Float32 command topic names remain supported.

Parameters on `autodrive_bridge`:

- `command_timeout`: positive finite seconds, default 0.25.
- `command_owner`: empty for any unique common controller, or a fully qualified name
  such as `/wall_follow_node` to restrict the controller.

### Reused temporary driving algorithm

`feature2_gap_test.launch.py` starts one bridge and the existing `WallFollowNode` with
its original `gap_controller.compute_command`. It loads the retained YAML and overrides
only `max_throttle` to **0.12** by default. Normal controller defaults remain unchanged.
The bridge is configured for `/wall_follow_node`. Do not start another bridge with it.
The test launch shuts its group down if either controller or bridge exits.

The retained algorithm inflates LiDAR obstacles for clearance, chooses a broad/deep
opening, and uses a pure-pursuit steering geometry. For a target angle alpha at lookahead
distance ell and wheelbase L, its nominal steering angle is:

```text
delta = atan2(2 * L * sin(alpha), ell)
```

This follows from the curvature of a circle passing through the target,
`kappa = 2 * sin(alpha) / ell`, and the bicycle relation `tan(delta) = L * kappa`.
Existing sharp-turn gains and throttle reduction are reused. The 0.12 test cap is a
normalized actuator input, not a speed in m/s. This is temporary mapless test driving;
Feature 4's measured-speed mapping controller is not implemented here.

Only signal handling was adjusted in the wall-follow ROS wrapper: Ctrl+C/SIGTERM now
works from detached test processes and reaches its existing zero-command finalizer.
The numerical driving algorithm and retained tuning were not changed.

### Watchdog mathematics and failure behavior

Let T be the timeout, t the monotonic evaluation time, and t_c the effective source time
of the newest accepted command on channel c. Each channel's age is:

```text
age_c(t) = t - t_c
safe_pair = exclusive_owner AND age_throttle <= T AND age_steering <= T
output = latest_pair if safe_pair else (0, 0)
```

At receipt, DDS reports when the publisher sent its message. Compute transport age with
the system clock, then project that duration onto the monotonic clock:

```text
transport_age = system_now - DDS_source_timestamp
t_c = monotonic_receipt_time - max(0, transport_age)
```

Thus a message that spent 0.20 seconds queued has only 0.05 seconds left when T=0.25;
its arrival does not renew it for another full timeout. Nonfinite timestamps, commands
already older than T, or source clocks more than 0.05 seconds ahead are rejected. This
local Windows/Docker setup shares a system clock; distributed machines require synchronized
clocks before using this source-age policy. ROS simulated time is not used for expiry.

The follower normally publishes both axes every 0.05 seconds (20 Hz), so T permits about
five missed command periods. This is separate from its existing 0.5-second LiDAR freshness
check. A live follower with stale LiDAR publishes a fresh zero pair; a dead follower
publishes nothing, so the bridge independently expires its last pair.

Publisher graph changes are sampled by the timer, command callbacks, and final socket
check. Ownership enforcement is subject to ROS/DDS discovery latency. A discovered
competitor is rejected even if it has not sent a value. Endpoint GIDs distinguish a
restarted publisher from the previous instance even when its node name is unchanged.
Any ownership transition discards queued commands sent before that transition.

This pinned Humble rclpy discards metadata in normal callbacks. `CommandSafetyExecutor`
preserves the DDS timestamps from `take_message` only for the two command subscriptions;
all other subscriptions keep the normal executor behavior. The runtime does **not** expose
a per-message publisher GID, so source ownership is enforced through the graph rather
than claiming a per-message identity check. The ROS integration test exercises this
compatibility path on isolated, non-actuating topics. Recheck this small executor adapter
when upgrading rclpy.

Both the ROS executor and socket callback can access the command state. A reentrant lock
makes invalidation, acceptance, and snapshot evaluation consistent across those threads.
This provides one validated output pair; the legacy two Float32 messages are still not
an atomic combined-command protocol.

Zero throttle removes driving input; it does **not** guarantee zero velocity or active
braking. Unity applies the checked pair on the next bridge exchange. If incoming simulator
packets stop, the last checked input cannot be delivered until transport resumes. A dead
bridge or disconnected simulator is outside an in-bridge watchdog's ability to command.
Physical braking capability and stopping-distance guarantees remain later work.

### Feature 2 acceptance and evidence

- [x] 16 core tests: both-channel expiry, transport age, invalid input, owner mismatch,
  competing publishers, endpoint restart, disconnect invalidation, and fresh-pair recovery.
- [x] Real ROS test: DDS timing through the pinned Humble executor, exclusive publisher
  discovery, timeout, competing publisher without a value, removal, and fresh recovery.
- [x] Final package builds in an isolated Humble workspace; installed test launch imports
  and creates its six actions. Focused style checks pass. All **58 tests** pass in ROS:
  20 retained gap-controller tests, 20 diagnostic-core tests, one diagnostic ROS test,
  16 command-safety core tests, and one command-safety ROS test.
- [x] Reused gap follower moves and steers under the 0.12 normalized throttle cap.
- [x] SIGSTOP and SIGKILL tests cause zero output without controller shutdown callbacks.
- [x] Two competing command publishers block both outputs; fresh operation recovers
  after removing the competitor.
- [x] Telemetry, physical coasting, and feedback checked; logs and bag finalized.

### Feature 2 live evidence

Artifacts: `diagnostics/feature2_20261024T211445Z/`, including `phases.jsonl`,
`state_samples.jsonl`, `live_test_summary.json`, `bag_info.txt`, bridge/controller logs,
diagnostic JSONL, and the raw bag. The bag contains **52,228 messages** over approximately
462 seconds; the finalized diagnostic JSONL contains 453 records. All artifacts remain
in the Windows bind mount. These counts include setup and post-test stationary time.

The user reset the car and selected Autonomous. The agent then drove the retained
controller and injected process/publisher faults. Maximum observed throttle was 0.12,
maximum speed about 2.98 m/s, and collision count stayed **0** throughout the test.

| Case | Gate zero observed | Zero actuator feedback | Physical result |
|---|---|---|---|
| SIGSTOP controller | 0.241 s after pause | 0.291 s | Still coasting when resumed after 2 s |
| Competing publisher | Both outputs zero for all 61 detected-conflict samples | Observed zero during conflict | Fresh control recovered on removal |
| SIGKILL controller | 0.267 s after kill | 0.367 s | Speed below 0.05 m/s after 1.17 s |

Samples are collected at nominal 20 Hz. Displayed delays include sample/scheduler and
transport latency; they are measurements, not hard-real-time guarantees. The gate's
0.25-second rule remains independently enforced at actual socket emission. Two delayed
command samples after resuming were rejected rather than treated as new live commands.
This run validates command expiry and exclusive publisher behavior, not calibrated
braking, optimal speed, or whole-lap navigation performance.

After testing, diagnostics and rosbag were cleanly stopped and the controller was removed.
The final bridge code was restarted and reconnected in `roboracer-feature1-live` with
`command_timeout:=0.25` and `command_owner:=/wall_follow_node`. It remains connected on
port 4567 with no command publishers and zero permitted output. `gap_controller.py`
remains unchanged. See the runbook for the combined test launch and separate-process
crash-test procedure.

The Feature 2 stopping evidence above is historical. The current stack uses
`command_owner:=/mapping_controller`; do not start the archived driver alongside it.

## Integrated Features 3-5: implementation and concepts

### Feature 3: sensor-only local motion and EKF

`local_odometry_node` consumes LiDAR, both raw encoders, gyro rate, and reset-related
counter changes. It never subscribes to simulator IPS, simulator odometry, or absolute
IMU orientation. `robot_localization` fuses its accepted measurements and exclusively
publishes `odom -> roboracer_1`. SLAM exclusively publishes `map -> odom`. The bridge
disables its former `world -> roboracer_1` transform in this launch. World odometry
remains available for the separate evaluation observer.

**Point-to-line ICP.** Convert each finite return to `p_i = r_i [cos(a_i), sin(a_i)]`.
Positive-infinity no-return beams provide no surface point. Estimate a normal `n_j`
per continuous neighboring surface in the previous scan. Match current points to their
nearest previous points, discarding correspondences whose nearest point has no valid
normal. Filtering those points out of the nearest-neighbor tree instead would create
false correspondences and stationary drift, which the curved-surface regression tests.

For current point p and previous surface point q, minimize the robust residual:

```text
e_i(x,y,theta) = n_i^T (R(theta) p_i + [x,y] - q_i)
J_i = [n_x, n_y, -n_x (R p_i)_y + n_y (R p_i)_x]
(J^T W J) delta = -J^T W e
W_ii = min(1, 0.025 / max(abs(e_i), 1e-9))
```

Iterate the small weighted least-squares system, initialized by the previous accepted
velocity and integrated gyro. The Huber weights reduce isolated bad matches. Reject
insufficient overlap, excessive residual, implausible motion, and poorly conditioned
`J^T W J`. Two parallel walls poorly constrain translation along the corridor: a small
residual alone is not reliable evidence of forward motion. Rejection leaves a missing
measurement and growing filter uncertainty, rather than asserting zero motion.

**Sensor offset and velocity.** The LiDAR is 0.2733 m ahead of the rear-axle frame. A
turn moves this sensor even when the rear axle translates little. Remove that lever arm:

```text
T_body_previous_body_current = T_body_lidar T_lidar_motion inverse(T_body_lidar)
xi = Log_SE2(T_body_motion) / delta_t = [v_x, v_y, yaw_rate]
```

The SE(2) logarithm accounts for translation during finite rotation; simply dividing
world-frame x/y displacement by time would give the wrong body velocity during turns.
A numerical Jacobian propagates scan covariance through these operations. The sensor
adapter accumulates SE(2) scan displacements and covariance via
`P_next = F_pose P F_pose^T + G_motion R_motion G_motion^T`, then publishes
`/local_odometry/lidar_odometry` in the local odom frame. Noise floors cover
discretization and matching error. Missing matches carry uncertain motion prediction
and increase covariance; they are not zero-displacement measurements.

This pose observation is deliberate: a velocity-only EKF over intermittent/repeated
scan packets gave less weight to larger noisy rate bursts than to repeated zero rates,
losing integrated displacement during turns. Fusing accumulated metric scan pose
preserves displacement. Do not fuse that pose and its derived twist as independent data.

**Encoder conversion.** Do not assume raw angles are wheel radians. Fit metric scale
`s = sum(forward_scan_displacement) / sum(mean_encoder_change)` over near-straight
0.8-1.2 second windows. Keep zero-displacement intervals in the window to avoid selecting
only favorable samples. Require at least 0.1 m motion, ten candidate windows, positive
scale, and relative median absolute deviation below 0.15; invalidate a previously learned
scale if its current candidate spread exceeds that threshold. Then `v_wheel = s * raw_rate`.
Until that evidence exists, wheel measurements are withheld. Configured scale is an
explicit alternative in the local-odometry launch, never inferred from ground truth.
Candidates overlap in time, so this spread is a consistency check, not independent
statistical confidence. Wheel slip and repeated simulator packets can still bias scale;
fresh LiDAR consistency gates reject gross disagreement before wheel-speed fusion.
Wheel speed uses a 0.2 second position-difference window to reduce packet jitter and
has weaker covariance than the scan-pose observation while this calibration is provisional.

**EKF.** The planar filter predicts a motion state and covariance, then incorporates
accumulated scan pose and accepted body velocities/yaw rates:

```text
x_minus = f(x); P_minus = F P F^T + Q
K = P_minus H^T (H P_minus H^T + R)^(-1)
x_plus = x_minus + K (z - h(x_minus))
```

Larger measurement covariance R reduces a sensor's influence; process noise Q allows
unmodeled motion and uncertainty growth. The YAML makes Q explicit. LiDAR contributes its accumulated **odom-frame scan pose** (x/y/yaw); derived twists
remain diagnostic outputs and are not fused a second time. Encoders contribute only
forward speed. Gyro contributes
yaw rate only when corroborated by recent LiDAR rotation. The first live run showed
raw gyro integration disagreeing substantially with observed rotation, so blindly
trusting that rate is inappropriate. The sensor adapter retains raw gyro as an initial
guess, independently checks the resulting scan fit, and rejects uncorroborated gyro fusion.
A valid scan match must **not** be discarded because an uncalibrated gyro disagrees.
The raw gyro seed is used only when consistent with the previous scan yaw rate; otherwise
matching uses the previous accepted scan velocity. Missing gyro interpolation alone does
not invalidate a good scan. Raw IMU receipt freshness is still checked for driving.
No lateral-zero pseudo-measurement hides slip. Closely related scan/gyro information
is correlated: these noise settings remain conservative tuning, not a calibrated
probability guarantee. Repeated scans are received with bridge timestamps, not verified
independent acquisition times. High-speed deskewing remains outside this slow-stage scope.

**Reset and failure behavior.** `/local_odometry/reset` clears differentiation histories
and requests a filter pose reset in one new epoch. Motion output pauses while it is
pending. Counter rollbacks coalesce reset requests; an epoch change disarms the driver.
Resetting when counters are already zero may be invisible to those counters. Stop and
restart the complete mapping stack after simulator Reset; never continue the same SLAM
graph across a teleported vehicle. The estimator can predict during missing data, but
the controller requires independently fresh scan/motion health before commanding drive.

**Tradeoff:** point-to-line matching is metric and fast for small motions, but depends
on static surfaces and sufficient geometry. EKF fusion provides continuous odometry and
uncertainty, but cannot remove global drift or repair incorrect units by itself. SLAM
supplies the global corrections in Feature 5.

### Feature 4: measured-speed slow exploration

The normal driving entry point now delegates to `mapping_controller_node`. The old ROS
wrapper is archived as `legacy_gap_node`; the numerical clearance-aware gap steering
is reused. `wall_follow.launch.py` starts the replacement complete stack. The old
Feature 2 crash-test launch explicitly selects the archived executable for reproducibility.

**Steering goal:** inflate LiDAR obstacles by car clearance and select a broad opening
with forward and previous-target preference. The archived controller used pursuit:

```text
delta = atan(2 L sin(target_angle) / lookahead)
normalized_steering = clamp(delta / delta_max, -1, 1)
kappa = tan(delta) / L
```

The user requested the simpler existing wall/follow-gap algorithm on 2026-10-24.
The experimental arc planner was removed. The normal mapping node reuses
`gap_controller.compute_command` and its original steering constants; pooled beams
retain the closest return and invalid beams remain blocked. The speed loop provides
measured-speed feedback without requiring the user to retune steering. The main user
settings are `target_speed`, `max_throttle`, and `wall_clearance`; other values remain implementation
and safety defaults. At the user's request, mapping wall clearance is 0.25 m instead of
the archived 0.35 m, and lookahead is shortened to 0.45-1.0 m for tighter turns. The
0.15 m close-side and 0.45 m frontal stop thresholds remain unchanged. This reactive driver can stop if it reaches an unrecoverable
corner, and cannot reverse out automatically. A complete corridor/path is deliberately
left to Features 6-7. It is not the future geometric racing line.

**Speed envelope:** target 1.5 m/s on straights by default, increased at the user's request. Limit it by curvature and coasting distance:

```text
v_corner = sqrt(a_lateral_limit / max(abs(kappa), epsilon))
d_available = max(0, path_clearance - margin - max(v_measured,0) * latency)
v_stop = sqrt(2 * a_coast * d_available)
v_desired = min(v_mapping, v_corner, v_stop)
v_reference_next = min(v_desired, v_reference + a_accel * delta_t)
```

The stopping expression follows `v^2 = 2 a d`; the latency term reserves distance before
the car responds. Downward reference changes apply immediately, while increases ramp
at 0.6 m/s^2. Initial lateral acceleration (0.5 m/s^2) and coast deceleration
(0.25 m/s^2) are provisional conservative settings, not measured friction limits.
Stopping relies on the simulator's actual coasting behavior: zero throttle does not
mean active braking. No negative-throttle braking semantics are assumed.

**Longitudinal feedback:** with error `e = v_reference - v_measured`, command
`u_raw = u_offset + k_ff v_reference + k_p e + k_i integral(e dt)`, then clamp
to `[0,u_max]` and limit upward throttle slew to 0.035 normalized units per second.
Throttle reductions remain immediate. The initial feed-forward was reduced after
a runtime restart changed observed response; measured-speed feedback corrects it.
The default throttle cap is 0.30; this is a ceiling, not a fixed driving command. Feedback speed is low-pass filtered with
`alpha = dt/(0.15 + dt)`, `v_filtered += alpha*(v_raw-v_filtered)` to reduce packet-rate
spikes; the response delay is part of the stopping-latency assumption. Integral limits and conditional integration prevent
windup at saturation; overspeed requests zero throttle, removes positive integral buildup, and retains
negative correction so excessive feed-forward does not cause a repeated limit cycle.
Ordinary speed error is corrected continuously; the early predictive coast cutoff
was removed because it caused unnecessary hesitation. A hard coast override remains
for speed more than 0.25 m/s above reference. Upward slew saturation suspends positive
windup. Brief health interruptions still request zero commands but preserve the last
validated upward-ramp allowance, avoiding a new multi-second ramp after every sample gap.
Disabled, stale, invalid, or reset inputs request zero commands and clear the integrator.
When recovering while still armed, initialize the ramp from measured rolling speed;
restarting every ramp at zero caused repeated unnecessary coast-downs. The independent Feature 2 bridge watchdog still enforces command expiry
and exclusive ownership at socket emission. Startup is disabled; explicitly arm through
`/mapping_controller/enable`. Losing scan/map agreement stops drive even if odometry
continues to publish predictions. Because coasting is gradual, early margins matter.

**Initial acceleration/coasting identification:** control JSONL and the synchronized bag
record measured velocity, requested throttle, steering, and health. `summarize_mapping.py`
fits a preliminary straight-motion model:

```text
(v_next-v)/dt = A u - B v - C
```

A is throttle effectiveness, B a speed-dependent drag term, and C a rolling-resistance
term. Chronological training/held-out splitting exposes poor extrapolation; rank checks
and nonnegative fitted coefficients reject nonphysical fits. The fit is reported, never
silently applied to the controller. Numerical differentiation magnifies scan noise and
actuator delay biases it. Broad excitation, repeated coasting trials, and stronger held-out
validation are needed before upgrading this to Feature 8 dynamics identification.
No tire friction coefficient can be reliably inferred from one gentle low-speed run.
Later, lateral excitation and a tire model will constrain `a_y <= mu g` and combined
longitudinal/lateral forces; those are intentionally not claimed as learned here.

**Tradeoff:** PI is simple, inspectable, and adequate at low speed, but it cannot anticipate
actuator lag like MPC. The geometry-derived speed envelope supplies a limited preview.
Slow mapping is separate from future curvature-optimal route tracking.

### Feature 5: active SLAM, persistence, and saved-map localization

`mapping.launch.py` starts the bridge, local sensor adapter, EKF, asynchronous SLAM Toolbox,
map-session monitor, and replacement driver. In mapping mode, SLAM matches scans to
nearby map structure, adds relative-pose constraints to a graph, detects candidate loop
closures, and optimizes the graph. An occupancy grid provides a view of free/occupied
space; the serialized graph retains the scan/pose information needed for localization.

For poses X_i and scan-derived constraints Z_ij, the graph objective has the form:

```text
minimize sum_(i,j) || Log(inverse(Z_ij) inverse(X_i) X_j) ||^2_(Omega_ij)
T_map_body = T_map_odom T_odom_body
```

The graph optimizer distributes loop error across earlier poses. The changing
`map -> odom` correction aligns locally continuous odometry with the global map without
giving the car two TF parents. A visually plausible partial map is not a verified loop.
Incorrect loop matches can fold similar corridors together, so response/chain/variance
thresholds stay conservative and the completed-map overlay still requires review.

`mapping_session_node` holds the latest map-to-odom correction between graph updates
and composes it with odom-to-LiDAR at the scan timestamp before projecting into the grid.
Humble 2.6.10 can retain an older correction timestamp while stationary; treating that
header as a stale sensor caused false stops. Independently require fresh receipt of
SLAM map-to-odom publications, fresh raw scans, and agreement with the occupancy grid. A distance transform gives distance to the nearest occupied cell.
The agreement fraction is `count(distance < 0.15 m) / finite_return_count`; require at
least 35 returns and fraction >=0.6. Allow a short TF publication delay before evaluating
a scan, while requiring fresh receipt of raw scans. This detects many lost-localization
cases, but a map can agree with its own recent scans despite global distortion. It is
a tracking gate, not independent map-quality certification.

The monitor records travel and flags a **return-to-start candidate** only after >15 m,
position within 0.75 m and heading within 0.4 rad of the initial LiDAR pose. Corrections,
short tracks, and odometry drift can defeat this heuristic. It never labels the map
reviewed/complete automatically. Feature 6-11 progression remains blocked pending real
loop/topology/overlay and relocalization evidence.

`/mapping_session/save` asynchronously saves `.posegraph` + `.data`, then occupancy
`.yaml` + `.pgm`, and writes a manifest checking artifacts. The service acknowledges the
request; monitor `save_status` for completion/failure. Draft maps are deliberately
saveable for debugging, always marked `map_reviewed_complete: false`. A successful save
is not approval of track completeness. Localization mode requires the graph files and
loads near map pose [0,0,0]; use simulator reset-to-start for that default, or send
`/initialpose` for a different known pose. It uses scan-to-saved-graph matching and a
bounded recent-scan buffer. It does not subscribe to ground truth.

**Tradeoff:** SLAM Toolbox provides established scan matching, graph optimization, map
serialization and localization services. It needs correct TF/timing and similar planar
geometry can produce ambiguous loops. Fine 0.025 m grid resolution costs CPU/memory;
the final settings require 0.1 m / 0.1 rad motion before graph additions, avoiding
unnecessary duplicate stationary scans. The earlier debug graph grew large while
zero motion thresholds were used; future mapping sessions use the corrected settings. Localization keeps a bounded recent scan history instead.

Primary references: [SLAM Toolbox Humble documentation](https://github.com/SteveMacenski/slam_toolbox/tree/humble),
[robot_localization configuration](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/params/ekf.yaml).

### Combined acceptance criteria and evidence

- Feature 3: stationary drift negligible over 30 s; correct forward/turn signs;
  aligned short-motion position error <0.25 m and yaw error <0.1 rad; degenerate
  scans rejected; only `odom` parents the car and only `map` parents `odom`.
- Feature 4: steady straight target tracking within 0.2 m/s after settling; no
  collisions; the current requested straight target is 1.5 m/s, with curvature and
  stopping envelopes reducing it. The bounded helper aborts sustained >2.1 m/s estimates; disable/staleness
  requests zero throttle; report actual coast-down time/distance and fitted model
  uncertainty before treating stopping margins as validated.
- Feature 5: complete track traversal without collisions, coherent closed map with
  reviewed seam/topology, saved artifacts present/readable, fresh-session graph
  reload/relocalization and short low-speed tracking. Reject partial maps for later
  racing-line progression even if mapping and saving work.

Final automated evidence: **88 tests passed**. A clean ROS package build and focused
lint passed. The ROS tests use
private remapped actuator topics so they cannot command the live simulator. Synthetic slow/fast
drag-plant tests, including 0.2 s sensor delay, verify speed feedback and overshoot control, in addition to saturation,
overspeed, obstacles, nonfinite inputs, stale input, disable, and epoch-change tests.

Initial failed Feature 3 drive: `diagnostics/feature3_20261024T174112Z` showed ~1.09 m
final position error and 0.338 rad heading error. Retained as failure evidence; it led
to the stationary correspondence correction and scan-yaw fusion.

Combined early drive: `diagnostics/mapping_20261024T180515Z/drive2` completed without
collisions. Local odometry final aligned error 0.029 m / 0.00023 rad; SLAM pose final
aligned error 0.139 m on this short segment. It did **not** pass speed tracking: health
pauses limited peak speed to 0.251 m/s. Preliminary response fitting was rejected for
insufficient straight-motion samples. These results do not prove a full mapping lap.

Runtime fixes discovered during integration: TF 0.25.23 deadlocked in paired
`waitForTransform` / `testTransformableRequests` calls (confirmed with a thread
backtrace); upgraded to 0.25.24, whose upstream changelog names that fix. Tiny ICP matrix
operations also oversubscribed BLAS threads; both odometry launches now set numerical
thread pools to one. Detailed reproduction and final run evidence belong in the runbook.

### Final simulator evidence and exact next step

The user approved Features 3-5 together, requested a 1.5-2 m/s target, then requested
simple existing gap steering and tighter turns. The final implementation uses the
existing follow-gap calculation, 1.5 m/s straight target, 0.25 m clearance, and
0.45-1.0 m lookahead. Curvature and stopping distance reduce speed through turns.
No reverse recovery, experimental arc planner, learned tire friction, or racing-line
planner is included. `legacy_gap_node` remains only for reproducing older tests.

**Successful tighter mapping run:**
`diagnostics/mapping_20261025T032930Z/close_gap/summary.json` and its raw bag.
Directory names are UTC; this run occurred on October 24 in New York.

| Measurement | Observed |
|---|---:|
| Completed lap plus closure overlap | 1 lap + 2 m; 38.59 s including coast recording |
| Collision-count change | 0 |
| Peak estimated speed | 1.572 m/s |
| Straight reference-tracking mean absolute error | 0.132 m/s, 88 evaluated samples |
| Healthy fraction while armed | 98.96% |
| Clearance-limit samples / overspeed-coast samples | 1 / 7 |
| Final aligned local-odometry position / yaw error | 0.037 m / 0.00095 rad |
| Final aligned map-position / yaw error | 0.241 m / 0.0104 rad |
| Coasting stop from ~0.626 m/s | Below 0.05 m/s in 1.10 s; ~0.261 m measured travel |

These are recorded measurements, not universal latency/braking guarantees. Most zero
throttle samples are ordinary coasting, not standstills. Earlier tuning caused repeated
coast/ramp cycles and a corner stall; those failed runs are retained. A later restart
showed that installed ROS entry points could load an older installed Python copy despite
PYTHONPATH: the final live tests rebuilt the package after edits and verified parameters
and diagnostic fields. Never infer live validation from a source-only edit.

**Saved map prefix:**
`diagnostics/mapping_20261025T032930Z/track_1792899689150760724`.
Its `.posegraph`, `.data`, `.yaml`, `.pgm`, and manifest are present. The save service
took several seconds; only `save_status: saved draft` establishes completion.
[Local map/trajectory overlay](diagnostics/mapping_20261025T032930Z/map_review.png)
shows a closed course. Raster review found 99.46% of free cells in one connected free
component and one significant enclosed nonfree region (13.75 m^2), consistent with a
single track loop. This supports topology review, not a dense footprint or racing-line
clearance certificate. Thin wall bands and occasional localization corrections remain.

**Fresh-process saved-map localization:**
`diagnostics/localization_final_20261025T034209Z/reload_drive/summary.json` and raw bag.
The initial pose was captured from the previous SLAM estimate, without simulator GT.
The stack was restarted in localization mode with local odometry reset at that physical
pose. Stationary scan/map agreement was 100%; all armed samples in the 12 s motion test
had healthy tracking. Collision change was zero. Final local-odometry error was 0.011 m,
and final map-position error was 0.065 m (yaw error 0.00575 rad). Coasting from ~0.518 m/s
took 0.90 s / 0.174 m to get below 0.05 m/s. This validates actual graph reload and
relocalization, not merely process startup.

**Replay regression:** on the earlier 75-second motion recording, preserving accumulated
scan pose and rejecting only the untrusted gyro prior reduced final EKF error from
6.75 m / 1.345 rad to 0.033 m / 0.0060 rad. Corrected replay data lives under
`diagnostics/localization_20261024T182847Z/corrected_replay_pose/`. The corresponding
ROS regression deliberately supplies the wrong gyro during a real synthetic turn.

**Remaining uncertainty:** simulator packet/header time differs from verified acquisition
time, and simulator response changed materially between runs. The preliminary straight
response fit from the final fast lap was rejected (nonphysical rolling-resistance term);
it is not silently applied. Friction coefficient and active-braking semantics remain
unidentified. Conservative acceleration/coasting/lateral limits are configurable priors,
not an optimized racing speed profile. Automatic map/racing approval remains off:
manifests default to `map_reviewed_complete: false` until a subsequent explicit corridor
and footprint review. Features 6-11 remain unimplemented.

**Current runtime:** `roboracer-feature1-live` is connected in saved-map localization
mode. The replacement driver is disabled, with target restored to 1.5 m/s and wall
clearance 0.25 m. One bridge, sensor adapter, EKF, SLAM node and driver are intended.
The next implementation feature is **6: ordered corridor and footprint clearance**,
only after the user reviews these results. Do not alter the mapping driver further
unless a concrete new simulator failure warrants it.

The paragraph above records the Features 3-5 handoff. The user subsequently authorized
Features 6-7; their implementation and current next step follow.

## Feature 6: ordered corridor and footprint clearance

Implemented in `track_geometry.py`, independently runnable with `plan_track --corridor-only`.
The input is a saved map YAML/image, not simulator ground truth or a hand-drawn track.
The operation is offline and publishes no driving commands. The gap follower remains
the existing fallback driver.

### Map interpretation and topology

Read resolution, translation, yaw, image orientation, negate, and thresholds. PGM image
rows point downward, while map-local y points upward, so flip rows and transform pixel
centers as `p_map = origin_xy + R(origin_yaw) * resolution * [column+0.5,row+0.5]`.
Unknown and out-of-map areas are blocked. The Nav2 trinary saver uses gray 205 for unknown;
this particular YAML has `free_thresh: 0.25`, which could otherwise reclassify gray 205
as free. The planner conservatively reserves that sentinel as blocked regardless of
that threshold. The source map is not modified; a SHA-256 fingerprint binds outputs to
the exact YAML/image. Serialized-graph localization is unaffected by this PGM issue.

Select the dominant connected free component (at least 98% of all free cells), require
it not to leak to the map border, and require exactly one substantial enclosed infield.
An open loop or a multi-loop/intersection map fails rather than guessing a route.
Small artifacts can be ignored for *topology construction*, but remain blocked in the
original grid used for all safety checks. This implementation targets a single annular
track, not arbitrary road networks or obstacles requiring a choice of branches.

### Ordered periodic reference and boundaries

Let D_outer be distance to the outside of the filled outer region, and D_inner distance
to the enclosed infield. Extract the closed level set:

```text
F(row,column) = D_outer - D_inner = 0
```

It runs between the two boundaries without skeleton spurs. Orient clockwise by default,
smooth raster stair steps with a periodic spline, and resample approximately every
0.15 m of physical arc length. The seam starts near map [0,0]. `--counterclockwise`
reverses the requested direction. A periodic cubic path explicitly satisfies equal
position, tangent, and second derivative at both ends; the seam is not an open join.

At sample i, the reference tangent gives left normal `n_i = [-sin(psi_i),cos(psi_i)]`.
Ray-cast both signs of that normal to the first blocked cell to obtain left/right
widths. The shared corridor stores ordered reference points, periodic knots, normals,
raw widths, lateral bounds and both closed boundaries. These are separate from the
geometric path and from any future velocity/timing data.

### Full car and uncertainty, rather than center-point-only checks

The initial assumed body, measured from rear axle, extends 0.40 m forward, 0.12 m rearward,
and 0.14 m to either side: 0.52 x 0.28 m total. Verify these conservative assumptions
when adapting to another vehicle. They are parameters, not hidden constants in the QP.
Safety and localization allowances are 0.06 m + 0.10 m. Additional sampling allowances
raise the required conservative footprint clearance to about **0.195 m**.

For pose (p,psi), transform a filled body sampling grid by
`q = p + R(psi) * [body_x,body_y]`. A distance transform measures each point's distance
to blocked map space. Subtract a grid/interpolation allowance before comparing with
the required margin. Validation samples the route at no more than approximately 0.02 m
and fills the body at 0.025 m spacing, including its interior. An obstacle under the
body cannot be hidden just because the center or four corners happen to be free.
Sampling allowances account for motion/rotation between checked poses and gaps between
body samples. This is conservative validation against the saved raster under the stated
geometry assumptions; it cannot certify unobserved objects or unmodeled localization error.

Also check self-intersections, spline cusps, steering feasibility, and exact periodic
seam continuity. The centerline remains a fallback only if it independently passes the
same checks. Unsafe/narrow maps produce `failure.json`, not an advertised valid route.

**Pros:** ordered and reproducible, uses the real map frame, handles rotated map origins,
and supplies a reusable corridor to later planners. **Limits:** assumes one closed
infield; smoothing and raster resolution need validation; maps with branches, gaps, or
obstructions through the reference may be rejected instead of routed around.

## Feature 7: iterative QP minimum-curvature line

Implemented in `minimum_curvature.py` with OSQP. A candidate shifts each periodic
reference control point laterally:

```text
p_i(alpha) = reference_i + n_i * alpha_i
kappa = (x' y'' - y' x'') / (x'^2 + y'^2)^(3/2)
J_actual = integral(kappa^2 dl)
```

The objective penalizes tight bends over physical path length. This can produce a
**longer but smoother** route; it is neither a shortest-distance objective nor proof
of minimum lap time. Velocity, tire friction, acceleration and late-apex timing remain
outside this feature. In particular, do not label the result a globally optimal racing
trajectory: it is a feasible local SQP improvement of the stated geometric objective.

### How each optimization step works

Periodic cubic interpolation is linear in the control points. Differentiate the spline
and the curvature formula analytically with respect to alpha. At the current iterate,
linearize `kappa(alpha+delta) ~= kappa_current + J_kappa delta`. Freeze local quadrature
weights `w = |p'| * delta_parameter`; the convex subproblem is approximately:

```text
minimize ||sqrt(W) (kappa_current + J_kappa delta)||^2 + epsilon ||delta||^2
subject to:
  lower_bound <= alpha + delta <= upper_bound
  |delta| <= 0.08 m
  |kappa_current + J_kappa delta| <= tan(0.52)/0.33
  clearance_current + J_clearance delta >= required_clearance
```

The physical steering limit is about **1.735 1/m**. Clearance derivatives include both
translation and the car's changing heading; otherwise a front corner could swing into
a wall even if lateral center bounds passed. Coarse footprint constraints are supplemented
by the actual limiting dense body samples from the preceding validated iterate.

OSQP solves the convex QP; then backtracking tests the **true** nonlinear objective and
the dense full-footprint/steering/seam checks. Accept only a safe step with a lower true
objective. If the solver fails or no validated descent step exists, retain the last
validated path, not an infeasible QP output. The report names the termination condition.
The final run stopped with `no validated descent step`, not a global-optimality certificate.

**Pros:** interpretable constraints, smooth closed output, substantial geometric improvement,
and a validated fallback. **Limits:** local rather than global optimization, depends on
map/vehicle assumptions, and is offline rather than a control-loop solver. A later
late-apex/minimum-time planner can consume the same `TrackCorridor` and return a
`PeriodicPath`; `validate_path`, exports, and map-fingerprint checks remain reusable.

### Outputs, validation evidence, and images

Final output: `diagnostics/planning_features_6_7/validated/`.
Open the [corridor overlay](diagnostics/planning_features_6_7/validated/corridor.png),
[optimized-line overlay](diagnostics/planning_features_6_7/validated/minimum_curvature.png),
and [curvature comparison](diagnostics/planning_features_6_7/validated/curvature.png).

- `corridor.png`: red outer wall, cyan inner wall, yellow ordered reference, green widths.
- `minimum_curvature.png`: orange optimized line, dashed cyan reference, sampled car bodies.
- `curvature.png`: curvature-colored route and signed-curvature comparison with steering limit.
- `corridor.npz`: versioned map-frame corridor, boundaries, normal widths/lateral bounds.
- `path.npz`: versioned validated periodic geometry, actual-arc-length samples and curvature.
- `path.csv`: `s_m,x_m,y_m,heading_rad,curvature_per_m`; deliberately **no invented speed**.
- `report.json`: objective, margins, map fingerprint, iterations and validation evidence.

`load_validated_path` checks schema, frame, validation flag and map fingerprint, then
revalidates the stored curve against the caller's current vehicle geometry. A failed
run cannot overwrite a populated prior output directory or leave a stale validated path.

| Saved-map result | Value |
|---|---:|
| Curvature objective, reference -> optimized | 4.25686 -> 3.54674 (1/m) |
| Objective reduction | **16.68%** |
| Optimized loop length | 32.6865 m |
| Minimum measured corridor width | 1.0917 m |
| Conservative minimum full-body clearance | 0.195051 m; requirement 0.195031 m |
| Peak optimized curvature | 0.59835 1/m; steering limit 1.73504 1/m |
| Self-intersection | None detected |
| Position / tangent / second-derivative seam error | 0 within numeric checks |
| Dense route poses / filled-body sample checks | 1,959 / approximately 560,000 |

Automated checks: **102 tests passed**, including 14 new planning tests for unknown pixels,
frame/rotation handling, open and multi-loop rejection, hidden body obstacles, narrow
tracks, curvature-Jacobian finite differences, genuine objective improvement, solver
failure/exception fallback, seam continuity, and artifact/map-mismatch handling. Focused
lint and a ROS package build passed. The installed `plan_track --corridor-only` command
also ran on this saved map, independently of Feature 7 optimization.

The final corridor/line/curvature images were generated from the saved map and visually
reviewed. **The new line has not been driven in simulation**: that requires the later
tracking/speed stages. `simulator_tracking_validated` and `speed_profile_available` are
explicitly false. The existing gap follower and its previously validated settings remain
unchanged. No driving was needed to implement or validate these static geometry stages.

**Exact next step:** review the three images with the user, especially the tighter
middle bend, inner-wall clearance, and lap seam. Then Feature 8 is dynamics identification;
Feature 9 adds a feasible speed profile, and Feature 10 adds trajectory tracking. Do not
silently start following this exported geometric line using the mapping controller.

Primary references: [OSQP convex QP form](https://osqp.org/docs/solver/index.html),
[SciPy periodic cubic interpolation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.CubicSpline.html),
[TUM global race trajectory approaches](https://github.com/TUMFTM/global_racetrajectory_optimization).

## Current iteration: speed planning and real-time nonlinear MPC

This section supersedes the preceding Feature 6-7 handoff. The user authorized the
tracker now, its velocity envelope, and supporting actuator identification. Feature 11
remains future work. `nmpc.launch.py` selects saved-map localization and exclusive bridge
owner `/nmpc_tracker`. It starts disabled; `/nmpc/enable` is its SetBool service.

### Path choice and computation lifetime

Closeness to a wall does not itself increase speed: `a_y = v^2*kappa`, so
`v <= sqrt(a_y_limit/abs(kappa))`. Using more track width to enlarge turn radius helps;
shifting the entire route toward a wall does not. The existing minimum-curvature line
already uses width where it reduces curvature. Its clearance margins are unchanged.

The geometric path is calculated **once offline**, then loaded from `path.npz`. Map
distance field, spline/arc lookup, speed envelope and symbolic model derivatives are
prepared once at startup. Online MPC updates only a short control sequence and predicted
motion along that fixed line. There is one SLAM Toolbox instance in **localization**
mode; no second mapper or repeated racing-line optimization runs in the control loop.
The gap follower remains available for mapping; it is not an additional racing driver.

### Feature 8: measured steering; explicit remaining priors

`scripts/identify_steering.py` uses scan-odometry displacement and heading, without
ground truth. In a low-slip window, `delta = atan(L*r/v)` gives an effective wheel
angle. A chronological 70/30 split fits `delta/steering_feedback`. In the earlier
close-gap recording, 98 excited windows give factor **0.9724**, relative median spread
**1.42%**, held-out yaw-rate RMSE **0.026 rad/s**, versus **0.254 rad/s** using 0.52
as the feedback conversion. Overlapping windows are not independent experiments.

**Feedback and command units differ:** `delta_measured = 0.97*feedback`, whereas
`command_normalized = delta_requested/0.52`. An early live implementation incorrectly
used the feedback factor for the command as well; this was corrected. Command/feedback
recording indicates about 0.15 s transport delay, separately from short steering lag.

Mass, inertia, tire cornering stiffness and friction remain configurable **priors**.
Friction 0.6 is not a measured track coefficient. Zero throttle means coasting; negative
throttle is not used as a brake. Coasting deceleration 0.25 m/s^2 is provisional. Full
Feature 8 identification remains incomplete; low-speed steering agreement does not
establish high-speed tire behavior or available grip.

### Feature 9: periodic speed envelope

`racing_reference.py` keeps geometry and timing separate. At arc length `s`:
`v_cap = min(pace, sqrt(min(a_y_limit, eta*mu*g)/max(abs(kappa), epsilon)))`.
Forward/backward passes enforce `v_next^2 <= v^2 + 2*a_accel*ds` and
`v^2 <= v_next^2 + 2*a_coast*ds`. Available longitudinal acceleration also respects
`a_x^2 + a_y^2 <= (eta*mu*g)^2`, using conservative endpoint speed/curvature.
Repeated **periodic** passes propagate braking across the lap seam, before a corner.

Initial pace is 0.6 m/s, lateral cap 0.8 m/s^2, and nominal grip reserve `eta=0.5`.
A 1.5 m/s pace is a ceiling, not a demand through every corner: this line's peak
curvature alone limits speed to approximately 1.16 m/s with that lateral cap.
These are feasible conservative profiles under assumed limits, not a measured optimum.

### Feature 10: model, control objective and real-time iteration

CoM state is `[X,Y,psi,v_x,v_y,r,delta]`; controls are desired speed and front steering
angle. Path/localization refer to the rear axle. Conversions are
`p_COM = p_rear + l_r*[cos(psi),sin(psi)]` and `v_y_COM = v_y_rear + l_r*r`.
Tracking cost and footprint checks convert back to the rear axle.

Dynamic bicycle slip angles are
`alpha_f = delta - atan2(v_y+l_f*r, sqrt(v_x^2+epsilon^2))`,
`alpha_r = -atan2(v_y-l_r*r, sqrt(v_x^2+epsilon^2))`.
Forces saturate smoothly as `F_y = mu*F_z*tanh(C_alpha*alpha/(mu*F_z))`, with a
longitudinal grip reserve. Lateral/yaw dynamics are
`dv_y = (F_yf*cos(delta)+F_yr)/m - v_x*r` and
`dr = (l_f*F_yf*cos(delta)-l_r*F_yr)/I_z`.

At low speed, `w = v_x^2/(v_x^2+v_blend^2)` blends toward kinematic targets
`r = v_x*tan(delta)/L`, `v_y_COM = l_r*r`. The acceleration constraint uses the same
blend. Scan-derived lateral velocity is poorly observable at walking speed, so its
rear-axle contribution is attenuated by this weight. Twist filtering uses 0.15 s.
These are low-speed modeling assumptions; they do not prove that sideslip is zero.

Longitudinal prediction uses a bounded speed servo with separate acceleration/coasting
limits; steering has first-order lag. RK4 substeps are at most 0.05 s. Published-command
history predicts forward through packet age, solve time and actuator transport delay,
so the optimizer targets the state when its command can actually reach the car.

The initial full IPOPT multiple-shooting implementation (`nonlinear_mpc.py`) often spent
180-220 ms on a solve. It is retained for offline comparison, not used by the live worker.
`realtime_mpc.py` performs a **real-time nonlinear MPC iteration** instead:

1. Roll out the nonlinear model with the shifted previous control sequence.
2. Evaluate prebuilt analytic Jacobians: `dx_next = A*dx + B*du`.
3. Condense state increments into the 30 control increments for 15 steps of 0.1 s.
4. Solve one sparse Gauss-Newton QP with OSQP, within a trust region.
5. Re-roll out candidate controls in the nonlinear model; backtrack and validate all
   constraints and filled-body clearance. A failed candidate cannot become a command.

The objective penalizes lateral/longitudinal path error, wrapped heading error, speed,
lateral velocity, steering away from feed-forward `atan(L*kappa)`, and command changes;
terminal tracking is weighted more strongly. Constraints cover steering and its rate,
speed-command acceleration/coasting, speed, combined grip and body/map clearance.
Nine footprint locations linearize conservative SDF constraints in the QP. A filled
rectangle is checked on every nonlinear predicted pose before acceptance. Required
runtime margin is 0.06 m safety plus 0.10 m localization allowance; the offline planner
adds sampling reserves. Sampled checks are not a continuous swept-volume proof.

One SQP step is a bounded local improvement, not a globally solved minimum-time problem.
CasADi batches nonlinear rollout, derivative and grip evaluations; map gradients are
batched across the horizon. General-purpose full-NLP iteration is removed from the
live cycle. `scripts/benchmark_mpc.py` reproduces timing against a different kinematic
plant; it never publishes ROS commands and is not a substitute for Unity testing.

### Supervision and remaining acceptance gates

The optimizer runs in a separate process. Nonfinite inputs, violated bounds, residuals
above 0.001, insufficient filled-body clearance, late results or old enable generations
cannot renew a command lease. One failed solve may retain the prior validated command
only through its original bounded lease; three failures latch a stop. A hard worker
timeout terminates it. The independent bridge watchdog still expires if publication
stops or another command publisher appears. Disable, collision/reset or odometry epoch
change also stops the controller. Fresh scans/steering/odometry and healthy frozen-map
localization are required. Excessive path/heading error or low clearance stops it.

Timestamped LiDAR returns inside previously free map space are checked against a
stopping-distance route preview. Known map walls are already constrained by MPC. This
is a stopping supervisor, not online obstacle avoidance. Unknown map cells stay blocked.
No simulator world pose or ground-truth odometry enters the controller.

Automated checks include periodic braking and grip reserve, yaw/projection wrapping,
finite standstill dynamics, reflection symmetry, no reverse from coasting, real
constrained solver output, malformed inputs and worker timeout termination. A complete
clean lap, corner/seam tracking, stopping and timing under concurrent localization are
required before raising default pace. Dynamic tire/grip identification remains a
separate completion gate even if a slow lap succeeds.

### Evidence and operating limits from this iteration

- Automated: **118 regression tests passed**, including actual ROS transport tests and
  the real IPOPT/RTI solver checks; focused lint and staged package build passed.
- Live initial full-NLP solves were approximately 180-220 ms. The first RTI version
  measured 29.9 ms median / 56.9 ms p95 in the latest partial Unity run. A 103 ms outlier
  was rejected; deadline misses and nonlinear infeasibility are logged separately.
- Profiling removed repeated OSQP backend discovery, batched Gauss-Newton matrix assembly
  and vectorized body constraints. The latest **numerical** 100-step cross-model bench
  measured **17.7 ms median / 24.2 ms p95 / 27.5 ms maximum**, with zero rejected results.
  Final distance to line was 0.0037 m; last-20 mean 0.0103 m. This bench ran beside the
  idle localization stack, but is not a moving-Unity timing or tracking guarantee.
  Evidence: `diagnostics/nmpc_benchmark_batched/benchmark.json` and `.jsonl`.
- Timing target and hard rejection threshold are distinct: expected solve time 0.03 s,
  hard limit 0.08 s, plus independent worker/bridge watchdogs. A feasible late iterate
  can seed the next optimization but never becomes an actuator command.
- Steering authority is capped at 0.35 rad during validation; the saved route requires
  at most about 0.195 rad. Both command and measured-angle conversions are tested.
- The QP includes the nearest **filled-body** point at each horizon pose in addition to
  the nine regular footprint samples, with 0.01 m interior linearization reserve after
  the initial pose. Post-solve filled-body checks remain mandatory.
- Stop recovery now records the actual published coasting request in command history,
  rather than retaining the preceding solver speed target. A supervisor transition
  invalidates pending results from the previous control generation. A regression checks
  that zero throttle used for a supervisor stop differs from healthy PI coasting at a
  nonzero speed target.

Actual-travel plots now use simulator ground truth **only in the evaluator**, transformed
by one fixed initial-pose SE2 alignment. No whole-trajectory fitting hides drift, and
the controller receives none of these ground-truth data. Green dashed curves show
sensor localization separately from blue actual travel and orange planned geometry.

Longest earlier partial test: `diagnostics/nmpc_20261025T050544Z/rti_clean_drive/`.
It covered approximately half the route without collisions, then stopped; no lap was
completed. Moving actual-travel distance-to-line RMS was **0.0731 m**, p95 **0.1384 m**,
including the initial roughly 0.31 m join from the reset position. Localized tracking
RMS was 0.0599 m. The difference is visible in the right turn and must not be described
as centimeter-accurate physical tracking merely because the localized trace looks close.

Images: `actual_vs_planned.png` (full route and the traveled portion),
`right_turn_tracking.png` (corner detail), `tracking.png` (speed/error history),
and `speed_profile.png`. A later partial run with the tighter steering bound is in
`diagnostics/nmpc_20261025T051721Z/rti_jitter_lap/` and has the same image/report names.
Its actual-travel RMS was 0.0781 m and p95 0.1589 m; it also stopped before a complete lap.

**0.6 m/s is a deliberate test pace, not a racing optimum.** The current 0.8 m/s^2
lateral cap and 2 m/s software ceiling are validation limits. For this 32.6865 m line,
a 5 s lap requires about **6.54 m/s average**; 4.5 s requires **7.26 m/s average**.
Those times are impossible under the current caps. They require retiring these bounds
after measured actuator, braking and grip identification, higher-speed model validation,
and checking command/sensor transport latency. The measured roughly 150 ms
command-to-feedback lag is separate from solver time; its split between actuator,
transport and measurement timing is not yet independently identified.

**Remaining gate:** a clean complete lap is not yet validated. Earlier tests exposed
transient map/odometry disagreement and new-obstacle/health stops, including inconsistent
predictions during stop recovery. Do not erase these rejections or raise throttle to
hide them. Inspect the new generation/history fix in a bounded drive, correlate any
remaining rejection with raw scan, map correction and actual travel, then validate a
full lap and controlled stop before increasing pace. Tire/friction identification and
the user's roughly 5 s racing objective remain unfinished.

Final recovery probe (`rti_history_lap`) could not start: conservative filled-body
clearance at its stopped pose was **0.1098 m**, below the **0.1600 m** tracking margin.
This is an infeasible initial-state constraint, not slow computation (probe median
24.6 ms). The controller now rejects arming from such a pose with an explicit
reset/relocalize message rather than repeatedly trying infeasible QPs. A fresh-reset
lap after the final history/generation fix remains pending. Leave the car disabled.
