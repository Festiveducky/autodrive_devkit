# Racing implementation progress

Last updated: 2026-10-27. Read this file and `SIMULATOR_RUNBOOK.md` before continuing.

## Saved-profile GUI-equivalent reproduction (2026-10-27 local)

User reported collision/clearance failures during Run saved. Ran the identical host
`racing_gui.py --cli run --preset 13p26s_20261027 --laps 3` execution path with an
explicit reset and Autonomous/Connect. Completed three route circuits, zero
collisions, rolling Unity laps **13.2757 / 13.2777 s**. Output and concise report:
`diagnostics/launcher_run_20261028T010842_294889Z/reproduction_report.json` (UTC folder).
No driving settings, frozen archive files or velocity envelope were changed.

Both failures used the same effective driving parameters as the original best;
only artifact/output locations differed. First failed recording's ground-truth
pose (evaluation only) started about 1.15 m from the archived reset position. Second
started correctly but raw controller logs contain 233.9/199.8 ms physical update
gaps immediately before the final-turn clearance fault; clean reproduction maximum
was 84 ms and had no intervals over 100 ms. This supports timing sensitivity without
identifying the cause of those delays. Build byte-compilation warnings are harmless.
The frozen supervisor's race_laps=0 log is its unused internal default; replay.py
uses the explicit --laps=3 and correctly completed three circuits. User will try to
reproduce; do not change tuning or relax gates based on an unconfirmed cause.

## Latest checkpoint: frozen records and simple launcher

Current-track best **13.259699821472168 s**, last 13.263699531555176 s; three route
circuits with zero collisions. Frozen `saved_profiles/13p26s_20261027` contains the
executed runtime, map/image/compressed SLAM graph, optimized line, exact reconstructed
velocity envelope, effective parameters, JSON evidence and SHA256SUMS. Source default
lateral budget is now the validated global **6.0 m/s²**; acceleration 2.0, coasting
1.5, preview 0.12 and steering remain unchanged. Earlier checkpoints below preserve
superseded experiments. No Git index changes were made.

Implemented: standard-library host `racing_gui.py` (Tkinter), Docker/ROS setup wrapper,
owned-session console manager, saved-profile library and clean-lap autosave. Buttons
Map and race / Run saved / Stop, plus track/profile selection and lap count. Both
fresh and replay modes default to **three racing laps**. Mapping and one-time
planning remain available; no extra driving controller was introduced for this UI.

Previous-track historical 7.3007 s and later stable 7.4266 s maps/paths/settings are
retained separately. Original executable source was not archived; these profiles
freeze a current compatibility runtime with explicit limitations. Their original
times are historical evidence, not a newly validated replay guarantee.

Concepts/math: skip the first finish crossing after racing begins. For successive
crossings require `abs(T_last - (stamp_next-stamp_previous)) <= max(0.15, 0.02*T_last)`.
Paired lap/count/collision/epoch telemetry from one bridge packet prevents matching
an old duration to a new count because of ROS delivery order. Faults, recovery,
startup acquisition, changed pace, resets and collision invalidate the interval.
Only normally completed sessions can promote `T_candidate < T_saved` for the chosen
track. This measures empirical lap performance; it does not establish a global
optimum or identify friction from a single lap time.

Copying and compression occur after stopping. Staged snapshots are validated and
checksummed, then atomically renamed; prior records are never overwritten. Generic
replay verifies map/path validity and exact stored velocity-envelope equality.
Track identity is selected by the user; no coordinate-specific planner/controller
rules were added. Incorrect labels/start pose, changed physics or runtime versions
can prevent reproducing a historical result. Manifests retain provenance.

Automated checks: native hidden Windows Tk construction, track/profile selection,
three-lap default and console listing passed; clean-lap/reset/collision/pace,
process ownership and immutable archive/profile tests passed. **303 tests passed**
(71.65 s), followed by 20 archive/promotion checks after provenance metadata changes.
Changed-file lint, installed ROS constructor/defaults, shell syntax, all three
replay checksum commands, GUI Docker/build preparation, and git diff --check passed.
The base-image dependency probe found missing newer libraries, so first-start setup
now installs them in the task container. Current-container dependency probe passed;
full clean-container network installation remains unverified. A real manager
start/Stop test with a dummy sleeping child also passed: the owned child exited,
its state/lock were removed, and no ROS driver was launched. Simulator validation: original 13.2597 run remains valid evidence;
new GUI/autosave and historical compatibility replays still need live acceptance.
Next: one fresh three-lap GUI run; inspect finished state and autosave_result.json,
then replay the current-track saved profile. No reset between mapping and racing.
Setup and console commands are at the top of SIMULATOR_RUNBOOK.md.

## Latest checkpoint: longitudinal localization recovery fixed and validated

### Fresh-map regression: spline knots, reproducibility, and retained fast path

Latest user steering: the integrated fresh-map run felt slower; compare against
the retained 14.06 s route and make optimization robust across tracks, rather than
discarding a known good result or adding section-specific speed overrides.

The end-to-end `full_speed_integrated_20261027T203439Z/run` **completed mapping,
planning and three full-profile racing laps, zero collisions**, then stopped.
However, latest clean Unity laps were 16.7544/16.8044 s. The 14.0571 s route and
all velocities/settings/recordings remain under the earlier `combined_maxpace...`
root. Do not present the slower fresh-map test as a 14-second validation.

Comparison evidence is saved under the fresh run:
`old_path_aligned.npz`, `old_path_refined_alignment.npz`,
`old_path_new_map_validation.json`, `warm_start_offsets.npz`.
Initial sensor-only alignment used the unchanged stopped vehicle pose between
recordings; occupied-wall ICP refined it (0.02193 m residual, 100% overlap), with
no simulator-ground-truth input. After alignment, the old 13.054 s model curve
misses fresh-map clearance by only about 0.000928 m (0.194103 vs 0.195031 m).
The fresh optimized curve was 15.7359 s model time. Input maps differ, but this
nearly feasible faster solution exposed optimizer/basis sensitivity.

**Root numerical issue:** racing-line offsets change distances between spline
nodes, but interpolation retained the centerline's knots. Reprojecting almost the
same old geometry onto the new centerline basis inflated model time to 15.898 s.
For the fresh path, changing only knots toward actual line-chord spacing reduced
model time 15.7359 ->14.2140 s; a clearance-safe partial blend gave 14.3879 s.
This produces artificial curvature-rate bottlenecks from parameterization rather
than substantial physical changes to the road.

**General correction now in source:** `optimize_parameterization` in
`steering_smoothing.py` performs two bounded outer cycles. Redistribute knots
toward racing-line chord lengths, normalized to retain the same total parameter
period. Node positions, unit corridor directions and physical width bounds do not
change in this step. Select only faster candidates passing dense nonlinear
footprint/steering validation, then freeze that new spline basis while applying
the existing quadratic/quartic smoothing QPs. Their analytic Jacobians remain
consistent with each frozen basis. All accepted stages decrease the real periodic
speed-profile time. No map section, direction, coordinate or old-track path is
hardcoded. This corrects initialization/representation sensitivity rather than
claiming a global optimum.

The final basis knots are returned in the planner report and serialized into the
output corridor as well as the path; a later planning call can reconstruct the
same geometry. CLI now also saves `speed_profile.npz` (s, xy, curvature, velocity,
length, limits and map hash). Geometry and speed stay separate interfaces.

Prototype on the fresh map: model time 15.7359 ->12.3248 after the first redistribution
and smoothing, then 11.7873 after the second; all footprint checks passed. This is
not live validation yet. The integrated planner calculation is running as terminal
session 3283, output `run/parameterized_optimizer`, log `.log` beside it. No driving
stack is active; the full-run bag recorder was stopped with SIGINT to owned PID
7313. `/tmp/full_speed_recording` and `/tmp/combined_run_dir` identify this dataset.

**Determinism correction:** source now explicitly sets OSQP
`adaptive_rho_interval=50`. Inspection of installed OSQP 1.1.3 showed its default
was already fixed-iteration /50; the earlier suspicion that timer-dependent rho
updates caused this regression was disproven. Synthetic fixed-input repetition
reproduces points, knots, offsets and model time to 1e-9. Different SLAM maps and
bases were the material difference. Do not repeat the timer-default claim.

Focused checks: 10 steering-smoothing/lap-time tests passed in 24.36 s, including
unchanged-waypoint knot redistribution, rotated/reversed tracks, serialization
basis consistency and deterministic repetition; lint passed. Final full suite is
currently running (session 72971). Next: inspect saved-map result, finish tests,
build, then validate the new route from the current stopped pose on the SAME
fresh map at its full computed profile. Do not remap again for that comparison.
Use the fresh run's final matched map pose to initialize; temporary old trial
scripts point at the previous map/frame and MUST be adapted before reuse.

### Retained speed result and full-profile integration (2026-10-27)

User asked to finish once improvements diminish and integrate mapping -> optimized
path -> immediate full-profile driving. Retain the validated general optimizer;
experimental direct finite-difference time polishing and coarse reparameterization
did not beat the validated candidate after constraints and were removed from the
production sources. No experimental unsafe curve was exported or driven.

Retained result: `combined_maxpace_20261027T192609Z/speed_peak12_1793132072`:
**three clean circuits, zero collisions, best Unity lap 14.0571 s, last lap
14.0611 s**, all 243 logged enabled samples tracking and using wheel velocity.
Peak logged cross-track error 0.0810 m; measured peak 6.1710 m/s. Baseline was
16.8224 s / 5.5106 m/s. This is a roughly 16.4% lap-time improvement, not a claim
of absolute tire/vehicle top speed or a global path optimum.

Candidate: `combined_maxpace_20261027T192609Z/run/speed_peak_smooth/path.npz`.
Model time at acceleration 2.0 m/s^2 is 13.0540 s. The second raised section still
has a residual local rate bottleneck; do not claim it now matches the first one's
speed. The quadratic/quartic smoothing improves the overall time without a
section-specific override. Further gains require a better numerical/path/dynamics
model, not a forced speed override through the remaining rate-limited geometry.

**Quartic extension:** IRLS weights the local steering derivative by its squared
magnitude to minimize an approximation to `integral |d(delta)/ds|^4 ds`, after the
quadratic pass. This emphasizes isolated spikes. Critical footprint samples from
dense validation are fed back into the next geometric QP so an unrelated corner
does not merely force a tiny global line-search step. Both passes retain only
strictly faster, dense-safe paths; failed or non-improving steps retain the source.
Original offset, footprint, steering-angle and steering-rate limits remain active.

**Production settings:** `racing_combined.yaml` now uses acceleration 2.0 m/s^2 and
speed preview 0.12 s, as in the retained live trial. Braking remains 1.5 m/s^2;
grip, steering authority and clearance margins were not raised/relaxed. These are
vehicle/controller parameters shared by tracks, not per-track turn tuning.

**New default workflow:** `pace_mode=full`. After stationary localization checks,
set the complete cached speed envelope while the tracker is disabled, then arm.
No multi-lap pace learning or rolling parameter jump is required. An aligned
initial pose uses normal acceleration immediately. If the stopped pose is off
the line by >=0.10 m or heading by >=0.12 rad, a one-time 0.5 m/s cap captures it;
after 0.75 physical seconds aligned the cap releases without disabling/restarting
the controller. This prevents the previously demonstrated off-line rapid-launch
failure while avoiding needless capture for an aligned car. Status exposes
`startup_path_acquisition`. The path/profile are cached; there is no SLAM or path
optimization during racing. `pace_mode=progressive` retains the old comparison.
Full mode defaults to continuous racing (`race_laps=0`); use an explicit finite
lap count for testing. Existing watchdog, localization and body-clearance stops
remain active. Tests verify full-mode profile selection before arming, no lap
ramp, no delay when aligned, and sustained capture when off-line.

Checks: **281 functional tests passed**, one warning, 53.48 s; changed-file lint
and colcon build passed. Mapping behavior was retained.

**Current end-to-end test:** `diagnostics/full_speed_integrated_20261027T203439Z/run`,
supervisor PID 7357 / terminal session 76422; sibling bag recorder session 15271.
Launch: `pace_mode:=full race_laps:=3 meters_per_encoder_unit:=0.059`.
Started from the current safely stopped pose without another reset; Unity
reconnected. Mapping loop recognized at 44.408 m; handoff/planning/racing pending.
No tests/builds/fits/plots while driving. Runtime pointers `/tmp/combined_run_dir`
and `/tmp/full_speed_recording`; old speed-comparison root remains recorded in
`/tmp/maximum_pace_recording`. Preserve recordings; user Git index is untouched.

### Speed optimization toward 14-second laps (2026-10-27, in progress)

User now requests minimum lap time, especially the apparent slowdown on the
second half of the bridge and early straight-line slowing. Keep automatic mapping
available, but reuse the saved map during optimization. No named corner, track
coordinate, phase window or per-track parameter is introduced.

Baseline combined run completed: **18 racing route laps, zero collisions**, full
mapping -> path generation -> acquisition -> pace ramp -> normal stop. Pace
increased from 2.0 to the calculated envelope peak 5.632997 m/s. Actual measured
peak was 5.5106 m/s; best Unity lap 16.8224 s. Every sampled enabled report said
tracking. Thus the slow section was primarily a planned speed limitation, not
buffering. See `run/speed_bottleneck.png` and `.npz` under the evidence root below.
Model time: 14.9362 s; removing steering-rate limits only as an offline diagnostic
gave 12.0785 s. The actuator limit was not removed from control.

Evidence root: `diagnostics/combined_maxpace_20261027T192609Z`.

**Path algorithm:** a new generic steering-smoothing seed minimizes
`integral (d(delta)/ds)^2 ds`, with `delta=atan(L*kappa)`. Spatial steering changes
require temporal rate `delta_dot=v*d(delta)/ds`; a wavy curvature profile therefore
forces speed dips even where the road appears open. Sequential QPs use exact
spline curvature/heading Jacobians, footprint-clearance linearizations, original
offset bounds and physical curvature limits. A smoothing step is retained only
if dense nonlinear validation passes AND the periodic speed-envelope lap time
`sum(2*ds/(v_i+v_(i+1)))` decreases. This is a time-improving seed for the existing
lap-time SQP, not a claim that the smoothest path is always fastest. A failed QP
or unsafe/non-improving proposal retains the source. Rotated/reversed synthetic
tracks and deliberately invalid solver proposals are tested.

**Planner consistency bug:** the previous optimizer computed velocity using a
1.0 rad/s actuator envelope, then rejected that velocity against a smaller
0.945 rad/s reserved planning budget. A reserved budget now also constrains its
objective velocity envelope. For maximum-speed operation, the combined workflow
and planner CLI use fraction 1.0, matching the tracker. CLI optimization now uses
the configured vehicle maximum_speed, rather than an old initial pace value.
The generated path remains calculated once while stopped. Mapping orchestration
still invokes this planner automatically on any newly saved track.

`run/speed_smooth_consistent`: validated model time **13.7153 s**, down from
14.9362 s; seven smoothing steps. Minimum body clearance 0.195064 m vs required
0.195031 m; planned steering rate 0.99194 rad/s <=1.0. This model improvement alone
was insufficient proof: the first trial stopped on its clearance guard, without
a collision. Its recordings are `speed_path_1793130547` and `speed_trials_bag`.

**Velocity-source bug:** wheel data was considered stale at 150 ms in source
selection, despite the propagation contract allowing the configured 300 ms
sensor_timeout. The car could therefore switch from ~4 m/s wheels to a false
1-2 m/s scan estimate while wheel data was still within the valid propagation
window. Source selection now consistently uses sensor_timeout; the configured
timeout itself was not extended. ROS regression covers the 200 ms case, retains
scan-motion detection of locked wheels and true stale-wheel fallback.

With this fix, `speed_wheels_1793131295` completed two circuits at a 5.5 m/s cap,
zero collisions, wheel source throughout, peak logged cross-track error 0.0682 m,
and **best Unity lap 15.3446 s**. Preview remained 0.35 s, so this isolates the
path plus source correction. 277 full functional tests passed before the small
source correction; its nine focused regressions and lint/build then passed.

**Current comparison:** `speed_preview20_1793131507` is testing 0.20 s preview on
the same path/cap. Baseline deceleration samples show speed/reference alignment
lag around 0.10-0.15 s, rather than 0.35 s; reducing excessive preview may recover
time from unnecessarily early slowing. Braking/acceleration/grip limits remain
unchanged. No unsupported stronger braking coefficient has been adopted: the
baseline has no sustained zero-throttle intervals to identify one reliably.
An exploratory understeer fit had only 20 suitable samples and poor consistency
at low load; do not adopt a fixed understeer multiplier from it.

### Automatic mapping-to-maximum-pace run (2026-10-27, completed)

Run: `diagnostics/combined_maxpace_20261027T192609Z/run`; recorder is in sibling
`bag/`. Supervisor PID 5042 / terminal session 5975, recorder session 1271.
User reset, Autonomous and Connect readiness is consumed by this run. No normal
reset is required between mapping and racing. Explicit encoder prior remains
0.059; no calibration/profile/steering/clearance values were retuned.

New progression semantics: default maximum_pace is the configured 12 m/s vehicle
capacity, clipped at runtime to the peak of the route's unrestricted configured
grip/steering-rate/acceleration/braking envelope. That peak is computed once from
the cached route, not during control updates. The session requests +0.5 m/s after
two clean route laps; the final increment may be smaller. After two clean laps at
the effective maximum it records `maximum_pace_validated`, coasts on the path,
then finishes. `race_laps=0` removes the previous 20-lap cutoff; an explicit finite
race_laps remains an optional early bound. This is a model-constrained maximum,
not proof of identified peak tire friction or absolute vehicle performance.

Healthy command-refresh/duplicate-physics heartbeats no longer spoil clean laps
or consume the next physical status timestamp. Real fault/recovery reports still
invalidate a lap; no missing entire lap can earn a pace increase. New tests cover
heartbeat/physical-stamp ordering and validation at the final partial increment.
**274 functional tests passed**, one warning, 45.33 s; changed-file lint and colcon
build passed. End-to-end maximum-pace trial is now under observation.

### Localization failure diagnosis and correction (2026-10-27)

Current state: all task-owned driving processes stopped after successful saved-map
validation. No reset/connect request is pending. The fix is implemented; recorded
failure replay and two live route circuits passed. Faster pace escalation and a
fresh end-to-end mapping handoff with this fix remain separate validation gates.

Evidence directory: `diagnostics/localization_trace_20261027T163646Z`.
The unchanged baseline reproduced the stop at about 11.437 m progress. Its bag
contains LiDAR, same-stamped raw odometry, filtered odometry, TF, map poses/status,
controller status, clock and evaluation-only simulator odometry. This finally
allows exact-input replay instead of tuning from status summaries.

**Root cause:** a long parallel-wall section did not observe forward position.
The odometry-to-map discrepancy grew to about 0.82 m. The old fixed 0.5 m recovery
window excluded the correct corner alignment; its boundary fit retained only
about 72.6% overlap. The correct fit had 100% overlap and ~0.013 m residual.
This is a bounded-search/uncertainty problem demonstrated from recorded inputs;
it does not establish a SLAM Toolbox implementation defect or a precise encoder
scale error. Map metric distortion and odometry scale can both contribute.

**Concept and mathematics:** for parallel walls, point-to-line residuals
`r_i = n_i dot (R p_i + t - q_i)` barely change when the car moves along the walls.
The normal-direction matrix has a weak eigenvector `u`; lateral position and yaw
can remain accurate while travel along `u` drifts. Keeping a fixed small search
window after an arbitrarily long unobserved distance incorrectly treats that
forward prediction as certain.

The localizer now uses a provisional 3% distance-scale standard deviation in this
weak mode. After unobserved distance `d`, its search radius is
`r = min(1.5 m, 0.15 m + 3 * 0.03 * d)`. This is a bounded uncertainty prior,
not a learned vehicle parameter. At `d = 11.46 m`, `r` is about 1.18 m.
Ordinary matching keeps its original bounds. Only after more than 1 m of weak
travel, when ordinary matching fails or reaches its boundary, evaluate 5 cm
translation seeds along `u`. Score each seed by mean squared nearest-wall
distance clipped at 0.10 m; this cheap 1-D search seeds the existing ICP fit.

A recovery must have >=95% beam overlap, <=0.025 m residual, observable geometry,
no local-search-bound saturation, total along-axis correction within `r`, lateral
correction <=0.15 m, and yaw correction <=0.08 rad. A large correction still needs
three distinct mutually consistent scans (3.5 cm / 0.015 rad consistency). The
weak covariance grows by `(0.03*d)^2`; a full accepted match resets the weak-travel
accumulator. No corner coordinates or track-specific direction are used. An
arbitrarily rotated/translated-map regression verifies this property.

Failure modes: repeated similar corners inside the bounded uncertainty window
can remain ambiguous; wrong geometry, absent returns, insufficient overlap or
corrections beyond the cap remain rejected. This is not global relocalization.
Future measured encoder calibration can replace the provisional scale prior.
No clearance, steering, throttle or racing speed-envelope settings changed.

**Recorded acceptance:** 952 paired scans; baseline 447 rejections vs two with
the fix (the first two confirmation scans). The third confirms an approximately
0.817 m correction, then matching continues. Replay median / p95 / maximum fit
times: 2.24 / 6.49 / 43.05 ms, including recovery. Replay outputs:
`run/raw_localizer_replay.json`, `run/recovered_replay.json`, `run/first_failure.npz`.

**Live acceptance:** `validation_1793120171` reused the same saved map and route,
initialized from the sensor-only replay's recovered stopped pose; no reset or
ground-truth initialization was used. Two route circuits completed at a 2 m/s
pace envelope, zero collisions, with only `tracking` reported while enabled.
Peak logged localized cross-track error was 0.0352 m. Live localization fit time
median / p95 / maximum: 3.38 / 8.84 / 23.52 ms. This run did not need a large
weak-axis recovery; that branch is verified by the captured-failure replay and
synthetic tests. Do not claim that live branch or faster laps were proven.
`validation_route.png` overlays the estimated driven path against the planned
line; its error trace is localization-based, not simulator ground-truth error.

An intermediate validation timed out during computer sleep: ~0.8 simulation
seconds passed over 30 wall seconds. User explained the sleep; no timing/control
change was made based on that anomaly. The subsequent awake run completed.

The node now logs predicted/matched/raw sensor poses, recovery selection and
search radius so future failures have the actual candidate/prior evidence.
Final automated checks: **272 functional tests passed**, one warning, 43.70 s;
changed-file flake8 passed. The recovery code was installed for the live test;
the additional diagnostic fields were checked afterward with the ROS localization
regression (24 focused checks passed) and are included in the final build.
Next step: fresh combined mapping-to-racing validation, then restore bounded
lap-based pace escalation; retain current path and speed profile until those pass.

### Latest completed trial: incremental acquisition validated (2026-10-27)

Run: `diagnostics/combined_capturesteps_20261027T162255Z`.
269 functional tests passed (one warning, 37.55 s); changed-file flake8 and colcon
build passed. The coordinator regression uses the actual tracker pace callback.
Unity automatically reconnected; no additional user prompt/reset was required.
Mapping -> planning -> localization -> acquisition at 0.5, 1.0, 1.5, 2.0 m/s ->
racing all ran automatically. Initial low-speed acquisition took about 8 seconds;
the subsequent alignment intervals passed at every step. The prior pace-jump
failure is fixed and live validated. This does not validate multi-lap racing.

Racing stopped around 10.437 m progress: the matched pose went stale following
rejected map innovations. Last persistent rejection was approximately
[-0.257 m, +0.054 m, -0.202 rad], residual 0.040 m, overlap 0.729.
Zero collisions recorded throughout. Explicitly disarmed, supervisor cleaned up,
then a passive bridge captured `failure_scan.npz`; that bridge was also stopped.
No driving processes remain. User readiness is consumed by this trial.

Evidence: `failure_alignment.png` compares the stationary scan at the TF prior and
an approximate simulator-pose alignment (evaluation only). Different local fits
remain possible; the picture alone does not establish a SLAM Toolbox defect.
Exported `mapping_scans.jsonl` and `map_self_audit.json`: 203/609 saved graph scans
audited, 199 accepted against the saved raster; accepted pose displacement median
0.027 m, p95 0.123 m, maximum 0.318 m. Four insufficient-overlap failures. This
rules out a completely unusable map but does not establish consistent corner
geometry or identify the live failure's cause.

Handoff inefficiency: loop detected at 43.343 m, but the coasting gate passed only
at 91.132 m. No clearance gate was relaxed. Follow-up: reduce the stopping horizon
after loop completion through controlled slowdown, rather than another full lap.
First priority remains isolating the localization failure: retain exact live
raw sensor pose, predicted map pose, scan and rejected candidate for replay; compare
with saved graph geometry before changing acceptance gates, calibration or pace.
Preserve the now-validated acquisition increments and original racing envelope.

**Resume checkpoint:** diagnostics/combined_capture_20261027T135058Z stopped safely,
zero collisions. Mapping, planning, localization and 0.5 m/s acquisition passed.
The coordinator then requested 2.0 m/s directly; the tracker correctly rejected
that jump (rolling increases are limited to 0.5 m/s). No owned driving processes
remained when checked after the pause. The old readiness replies are consumed.
The coordinator now requests 1.0, 1.5, then 2.0 m/s, requiring a fresh sustained
alignment interval at every stage. Regression delegates parameter requests to the
real tracker pace callback. Current checks and live repeat are pending.
Conversion remains an explicit 0.059 comparison, not an adopted default.
User preference: start the bridge before requesting Reset + Autonomous + Connect
together, unless a separate prompt is technically necessary. No reset between
normal mapping/racing phases. No tests/builds/fits/plots while driving.

Latest run's stop: static matching remained healthy, but launch began ~0.504 m off
the planned route. The tracker accelerated toward 2 m/s while a large right/left
steering reversal was still rate-limited; speed reached ~1.7 m/s during capture.
Body-clearance guard stopped it after ~1.5 m, zero collisions. This is a startup
path-acquisition problem, not a map rejection. No bounds or margins were relaxed.

New automatic phase: start tracker at min(0.5, requested initial pace) m/s, then
wait for fresh measured error <0.10 m and heading error <0.12 rad continuously for
0.75 physical seconds before each increase of at most 0.5 m/s until the requested
initial pace is reached. Existing speed
ramps handle acceleration. Duplicate ticks/heartbeat-only reports cannot earn
alignment; stale inputs, localization recovery and faults reset the interval.
A 30 s failure stops the workflow. Normal racing lap/pace counting begins only
after acquisition. Status adds heading_error_rad. This works on curved routes as
well as straights; it does not require a named corner or fixed handoff distance.
Unit tests cover sustained alignment, duplicate/heartbeat/gap handling, recovery,
and coordinator ordering. Initial live acquisition passed; incremental release
and subsequent pace progression still require live validation.

The guarded saved-map audit succeeded: final minimum body clearance 0.196566 m
vs required 0.195031 m; peak curvature 1.56835/m vs limit 1.73504/m; length 46.228 m.
A 0.002533 m model-error retry at iteration 8 enabled a full accepted restoration
step. The final descent retains the original physical clearance requirement.
**256 functional tests passed**, one warning, 43.72 s; changed-file flake8 and
colcon build passed. This code is now installed in /tmp/mapping_ws.
The subsequent combined_restored... run passed mapping -> planning -> localization
-> racing with no reset between phases. It completed one full 46.382 m route lap
in 26.3036 physical seconds at the initial 2 m/s pace (including launch), with zero
collisions. It reached 56.778 m progress before stopping on the next pass. This is
one geometric route lap, not a claim of a fast, complete Unity timing lap.

The stop was a legitimate accumulated weak-direction recovery: 0.4319 m along a
straight after 16.3 m of odometry-supported travel. Fresh wall fit residual 0.01294
m / overlap 1.0, with strong normal diversity 0.2366, but the old 0.4 m tracking
innovation eligibility bound prevented even collecting confirmations. It was still
within the matcher's unchanged 0.5 m local search gate. No collision occurred.

MapLocalizer now remembers the weak translation direction after partial geometry.
A later FULL-geometry correction may recover up to 0.5 m along that direction,
only with <=0.15 m transverse correction, <=0.08 rad yaw change, strong existing
residual/overlap gates and THREE consistent distinct scans. Lateral/yaw eligibility
does not expand. Full accepted geometry clears the weak-direction history. This
does not identify encoder scale: the ~2.6% distance discrepancy needs held-out
calibration/map-consistency evaluation after uninterrupted laps.

**258 functional tests passed**, one warning, 39.74 s; changed-file flake8 and build
passed. Regression reproduces a 0.43 m weak-axis offset and verifies confirmation
recovery; matching lateral or yaw errors still reject. Captured stationary scan
also yields a clear 2 m mapping arc, so the current repeat needed no user reset.
Multiple clean laps and automatic pace increases are still pending.

The October 27 recovery_live... run mapped/planned/armed without a disconnect but
stopped on the first long straight: correction exceeded the unchanged 0.5 m local
search bound after 12.47 m of weak-axis travel. Car was disarmed, zero collisions.
Do not widen the search/innovation limits again. Investigate metric conversion.
Three known recordings' well-conditioned, nonpartial, low-yaw wheel/LiDAR windows
give scale medians 0.05823, 0.05832 and 0.05791 m/unit (70/53/41 samples), below
the old 0.060904 calibration. Per-sample MAD remains 0.0042-0.0052, so these are
noisy diagnostic estimates, not a confident new learned calibration. Unity speed
was used only for independent evaluation, never to fit the conversion.

Added an explicit `meters_per_encoder_unit` launch option. Zero preserves the
existing file-based calibration; a positive value selects a vehicle prior and
passes an EMPTY calibration filename to the frontend so the old file cannot also
be restored. The old calibration file/default remains unchanged. The current
trial selects 0.059, the previously audited nominal Unity wheel-radius prior
(radian encoder model), with online refinement disabled. This is vehicle geometry,
not a track-specific fit or automatic learned-parameter claim. Steering, grip,
speed profile, path rules and all localization/clearance gates remain unchanged.

**262 functional tests passed**, one warning, 46.21 s; changed-file lint and build
passed. New tests prove conversion-mode selection and reject nonfinite/out-of-range
values before child startup. Current trial reports conversion 0.059 in live health.
User requested a generated-path image; showed recovery_live.../minimum_curvature/
minimum_curvature.png with planned route/centerline/footprints clearly distinguished
from actual driven trajectory. The image reflects that completed map, not the
current still-being-built map.

Radius-prior comparison: mapped/planned/armed, then stopped on the same local-
search bound. It is NOT adopted as a new default. Independent evaluation showed
the filtered odometry within about 0.2 m on that straight, while matching wanted
more than 0.5 m; conversion alone did not resolve it. A passive bridge (no driver)
captured stationary_scan.npz after user Connect and was then stopped cleanly.
Offline fit: predicted sensor [18.9428,0.2661,0.6130], best fit
[18.3535,0.3013,0.6042], a 0.589 m correction, residual 0.00958 m / overlap 1.0.
Initial-alignment Unity evaluation sensor was [18.6440,0.2424,6.8882], so both the
continuous prior and saved-map metric contribute. Do not claim large raw drift
or identify a new encoder conversion from this comparison.

The local optimizer previously aborted as soon as an unconstrained Gauss-Newton
step left the 0.5 m / 0.25 rad window, before checking a feasible boundary pose.
It now solves the coupled quadratic WITHIN that unchanged translation ball/yaw
box. A scalar multiplier enforces the ball; yaw is free or active at its bound.
The full step remains subject to actual inlier residual/overlap/geometry checks.
Only weak-axis recovery with >=95% overlap and normal diversity >=0.1 can use the
configured 5 cm residual gate at an active bound (ordinary large-correction quality
buffer stays stricter). THREE distinct consistent fits are still mandatory. A
following small update can remove remaining bias. No search/pose bound or body
clearance was expanded. Captured bounded fit: 0.5000 m, inlier RMS 0.04672 m,
overlap 0.97784, 0.0137 s; next fit residual 0.01488 m. Status adds at_search_bound.

Confirmation now compares transforms at the current vehicle pose rather than at
the arbitrary odometry origin. This prevents milliradian yaw variation from
appearing as decimetres of translation with a far-away origin. All consistency
thresholds remain unchanged. Regression repeats the same data with a [100,-50]
odometry-origin shift. New constrained-step tests compare against independent
SLSQP and verify a 0.57 m offset resolves through confirmed <=0.5 m updates.
**265 functional tests passed**, one warning, 40.38 s; changed-file lint and build
passed. An earlier full check caught a numpy.bool_ status serialization bug; it
was fixed before build/live use. Current live repeat tests these matcher changes.

October 27 resume: the previous combined_weakrecovery... attempt saved/planned
successfully, but Unity disconnected during planning (bridge log wall time
1793064290.8766). New localization stayed at stamp_s=0, waiting for scans/clock,
and the 30 s stationary handoff validation timed out. It never armed. This is a
transport interruption, not new evidence against the recovery algorithm. All its
children exited. The fresh run above repeats from a user-reset start, with Unity
kept connected through stationary planning. No new tuning or code changes.

### Concept: repairing the reference without relaxing the car constraints

A boundary bisector locates the middle of the free corridor, but a car's front
corners sweep sideways as its heading changes. A free center point therefore does
not prove that the whole rectangular body has adequate clearance. With nodal
lateral offsets alpha and body clearance d(alpha), the QP uses the local model
`d(alpha + delta) ~= d(alpha) + J_d * delta >= d_required + guard`.
The full spline and dense body samples then check the actual nonlinear clearance.
If a useful proposal misses the target, the model-error guard grows by the measured
deficit and its limiting samples are added to the next QP. The accepted path stays
unchanged until a proposal passes the full footprint gate. The physical requirement
`d_required` never decreases. Once feasible, ordinary curvature descent resumes.
Repair can temporarily increase integral squared curvature: an illegal low-curvature
reference is not a valid comparator/fallback. Final export still requires
`abs(kappa) <= tan(max_steering)/wheelbase`, a continuous seam and no self-crossing.

### Concept: recovery when distinct geometry returns

After parallel walls leave translation along a unit direction u uncertain, a new
full-geometry fit can resolve that distance. Decompose its innovation as
`delta_p = a*u + b`, where b is perpendicular to u. The extra recovery permission
requires `abs(a)<=0.5 m`, `norm(b)<=0.15 m`, `abs(delta_yaw)<=0.08 rad`, existing
strong residual/overlap gates, and three mutually consistent distinct scans.
It therefore permits accumulated corridor-distance correction without granting a
larger sideways or heading jump. Bad/duplicate scans cannot earn confirmation.
The direction and distance history reset after a full accepted correction. This
is an estimator recovery mechanism, not a learned vehicle-parameter update.

The preparation/test details immediately below describe earlier states of this
same resumed iteration; the current live run and completed checks above supersede
their pending status.

User resumed after reboot. Docker Desktop and roboracer-feature1-live were started.
The narrow Windows localhost:4567 TCP check now succeeds; WinError 10055 did not
recur. No broader host inventory/search was performed. Unity reset/Autonomous is
ready (user reply consumed only as preparation; bridge/drive have not started).

Planner now attempts footprint repair instead of immediately rejecting a reference
whose body is a few centimetres short of clearance. Every ACCEPTED iterate still
passes full dense footprint validation. Repair may increase curvature objective;
an unsafe reference is never a fallback. Failed nonlinear predictions trigger
bounded retries from the unchanged seed with extra critical footprint constraints
and a model-error guard; this is not a change to physical clearance requirements.
The same retry is available during private curvature restoration. Final exports
still require footprint, steering, seam and intersection checks. Reports distinguish
feasibility_restored from fallback_used, including repairs that worsen curvature.

New targeted suite: **21 planner tests passed**, including a safe repair requiring
increased curvature and rejection when the solver cannot repair an unsafe seed.
Full suite/lint running in terminal 18633. Current saved-map audit is terminal
61911, outputs under the previous combined_observable.../restoration_guard_*.
The first unguarded audit repaired the 3 cm footprint deficit but stalled at peak
curvature 1.762/m vs allowed 1.735/m. Guarded audit is pending. No new live driving
has occurred, and staged package build has not yet been refreshed for this change.

Next: inspect guarded saved-map result, complete full checks/build, then start the
combined workflow from the reset Unity start and ask Connect when it is listening.

## Previous pause checkpoint (historical)

User chose to restart Windows and resume later. Stop work until an explicit resume.
Passive bridge PID 2829 was sent SIGINT; no driving controller was running. Before
that, all children of combined_observable_20261027T004853Z exited after planning
failed. User reset Unity afterward, so do NOT reuse the old stopped pose as the
current car pose. Docker/container runtime must be reverified after reboot.

Narrow network check only (user explicitly requested no broader computer search):
- Windows Python socket.create_connection(('127.0.0.1',4567),timeout=2) raised
  **WinError 10055**, insufficient buffer space / queue full.
- Identical container-local TCP connection succeeded with passive bridge listening.
- This confirms a host socket-resource failure in addition to the earlier bridge
  shutdown after planning rejection. No network settings changed, no unrelated
  processes closed, no host files searched. The aggregate Windows socket query
  stalled and was cancelled without output. Do not repeat a broad inventory.
- No evidence establishes the exact resource owner/cause; do not claim a specific
  app or exact port-count exhaustion. User will restart Windows instead of deeper
  inspection. After resume, verify only the bridge/port connection first.

Latest code: **254 functional tests passed**, one warning, 39.80 s; changed-file
lint and colcon build passed. Normal-diversity localization fix is installed in
/tmp/mapping_ws but NOT yet live-racing validated. Actual saved-scan replay and
ideal-ray regression results are detailed below. Do not advertise a full racing
lap or automatic pace increase: neither is validated on this track yet.

Latest live run: diagnostics/combined_observable_20261027T004853Z, pointer
/tmp/combined_run_dir. It mapped 44.975 m to closure, coasted at 45.417 m, saved map
mapping/track_1793062216585850798, then rejected the reference footprint before QP.
Stopped mapped pose was [-1.212697617, 0.121749637, 0.350482536], counterclockwise;
THIS IS HISTORICAL because the user reset Unity later. No collisions recorded.

Offline smoothing sweep on that same unchanged map: smoothing .015/.025/.035/
.05/.075/.1 produced minimum reference body clearances .18190/.17641/.16587/
.15377/.14468/.17584 m, all below required .19503 m. This is a modest positive-
clearance deficit, not the old zero-gradient unknown-cell problem. No route was
exported or driven, and no clearance, safety or localization margin was reduced.

Exact next implementation step after resume: let the planner attempt a GENERIC
private footprint-feasibility restoration instead of immediately rejecting every
unsafe reference. A first accepted proposal must pass the complete dense footprint
gate; steering restoration can follow. Do not export an unsafe fallback or simply
loosen margins. Consider allowing an objective increase when restoring footprint
feasibility and retain explicit report labels. This change has NOT been made.
The current minimum_curvature.py still raises on unsafe reference before its QP.
After implementation/checks, run a fresh combined attempt from the reset Unity
start; no reset should be required between normal mapping and racing phases.

Everything below is historical evidence; this PAUSED checkpoint overrides active
run instructions and old pending Connect prompts.

## Previous resumed checkpoint and implementation evidence

User resumed on October 26. Docker had stopped during the pause; it was restarted.
Current run: `diagnostics/combined_observable_20261027T004853Z` (UTC directory name),
pointer `/tmp/combined_run_dir`, supervisor PID 2676, terminal session 91847. Starts
from the previous stopped position without another Unity reset. Waiting for Connect.
The captured stationary scan yields a checked 1.95 m mapping turn arc, so a physical
reset is not currently required. Driving remains disabled until stationary gates pass.
No tests, fits, builds or plotting while driving. Racing is not yet live validated.

Implemented and checked since resuming:
- The 5 cm/observed-once saved-data replay now produces a fully validated route.
  Curvature objective 12.6721 -> 7.2821 (42.53% reduction), peak curvature
  1.5188/m, body clearance 0.19615 m vs required 0.19503 m. No margin reduction.
  Evidence: old combined_loopguard.../seed_audit/scaled_1793058829624295488.
- Root cause of the optimizer stall was numerical termination, not demonstrated
  geometric infeasibility: its first QP had primal residual 1.53e-7 but exhausted
  20,000 iterations on dual residual 1.99e-4 in the original objective units.
  Dividing H and g by max(1, max(diag(H))) leaves the QP minimizer unchanged and
  makes termination less dependent on node spacing. Approximate solved proposals
  are allowed only through finite-value, offset-bound and dense nonlinear checks.
- Private curvature restoration preserves the complete footprint gate while
  progressively reducing excessive curvature. Only a final steering-valid curve
  can be exported; no intermediate curve is a driving fallback.
- Runtime raster is now 5 cm with min_pass_through=0, supported by the replay.
  Karto tests pass_count > threshold, so this requires at least one actual ray;
  unobserved cells remain unknown/blocked. At 10 m, 0.25-degree rays are 4.36 cm
  apart, so 2.5 cm cells with three-pass evidence can leave sampling holes.
- Combined workflow uses racing_combined.yaml, which preserves the grip preset
  except steering authority: 0.52 rad physical maximum, instead of the old 0.35
  cap. The new route needs about 0.47 rad; the old cap cannot follow it. The old
  standalone preset itself is unchanged.
- Speed planning now optionally bounds steering slew before the unchanged periodic
  grip/acceleration/braking passes. With delta=atan(L*kappa),
  d(delta)/dt = v*d(delta)/ds. Each segment caps both endpoint speeds by
  steering_rate*ds/abs(delta_next-delta). The backward pass slows before a rapid
  steering change; it cannot introduce an abrupt velocity jump or an added stop.
  Runtime and offline time planner use the same configured rate/wheelbase.
  Default numerical SpeedLimits without a rate preserve their old behavior.
- Time-planned replay passes footprint, angle and rate checks: predicted 15.119 s
  vs 15.213 s baseline at maximum pace 5.5, peak planned slew 0.9891 rad/s.
  These are model estimates for this longer new track, not measured Unity laps.
  Evidence: old combined_loopguard.../seed_audit/timed_slew.
- **239 functional tests passed**, one warning, 45.00 s. Changed-file flake8 and
  Devkit colcon build passed. Tests include private restoration, approximate-QP
  rejection/validation, periodic slew bounds, braking continuity and constant
  curvature without added slew slowing.

The first resumed live run, combined_feasible_20261027T000105Z, mapped 43.848 m
without collisions and passed BOTH offline planners on its fresh map. It failed
to arm because the return gate stopped during the hairpin exit: parked yaw -0.366
rad, full-body conservative clearance 0.017 m (saved SLAM) / 0.012 m (static match),
below the unchanged 0.080 m hard tracking margin. Static matching residual was
0.021 m, overlap 1.0; it agreed with SLAM within about 4.4 cm. The nearest blocked
cells were occupied wall, not unknown cells. No localization jump or margin change
explains this failure. See that run's handoff_clearance.png.

The new coasting gate latches lap completion, then keeps the mapper driving until
the predicted zero-throttle footprint is clear for 0.3 s. Prediction uses the
existing mapping prior d=v*latency+v^2/(2*deceleration), current bicycle curvature,
the controller's three-second steering-hold expiry, and the same full planning
footprint/margin. Live /map is cached; unobserved cells remain blocked. No corner
IDs, fixed waiting distance, GT, reset or second driver are used. The post-stop
tracking gate still independently verifies clearance. The deceleration is a prior,
so a successful prediction is not claimed as measured braking identification.

After this change: **244 functional tests passed**, one warning, 36.37 s; changed
file lint and colcon build passed. New tests cover future collision despite a safe
current pose, angled footprint near a wall, unknown cells, rigid frame transforms,
left/right curves, and retaining lap completion while seeking a clear stop.

Live coasting-gate run combined_coastgate_20261027T001041Z verified lap detection
at 43.890 m, continued to 49.079 m, then stopped nearly straight at map pose
[4.75049, -0.15407, 0.01236]. Both planners, static localization and /nmpc/enable
passed automatically, and phase `racing` was reached with NO reset between phases.
Zero collisions. Driving then stopped in the long parallel-wall straight because
the map matcher required full-rank geometry. The driver was explicitly disarmed.
A second manual interrupt interrupted cleanup; only that run's remaining owned
processes were terminated. One subsequent launch correctly refused duplicate nodes
(combined_partialmap_20261027T001732Z); it never spawned a second bridge.

Static scan-to-map matching now supports explicit partial observability with a
valid synchronized odometry prior. For H=J^T W J=V diag(lambda) V^T, solve only
the two observable eigenmodes; the null corridor direction stays at the odometry
prediction. Default matcher calls still reject degeneracy, rank below two remains
invalid, and residual/overlap/local-search/innovation gates are unchanged. No map
or controller margins changed. Partial fits publish their label and covariance:
weak-mode variance starts at 0.05^2 and adds (0.01*distance_since_full_match)^2,
a provisional 1% odometry-distance uncertainty prior, not learned identification.
Nonparallel geometry restores the full map correction and resets that distance.
The node already requires valid fresh frontend odometry before attempting updates.

After partial matching: **248 functional tests passed**, one warning, 37.19 s;
changed-file lint and Devkit build passed. Regressions verify unobservable distance
is preserved, lateral/yaw drift is corrected, nonparallel geometry recovers the
distance, rotated corridors behave equivalently, and empty/lost/rank-one scans
remain invalid. Live validation is pending in the current run above.

Partial-map trial combined_partialmap_20261027T001839Z again completed mapping,
coasting, both planners and racing arming without a Unity reset. It passed the
previous degenerate-corridor failure and tracked about 40 m, zero collisions,
then stopped because a sparse outlier minority vetoed map quality. The stationary
scan captured in rejected_match.npz has 95.5% of returns within 2.5 cm, but 99th
percentile normal error 0.326 m / maximum 0.444 m; raw RMS 0.05468 m exceeded the
unchanged 0.050 m gate. Huber-weighted RMS was only 0.01916 m. The fit already
downweighted those returns, but final unweighted validation included them fully.

Map fitting now performs Huber alignment then inlier polishing (normal residual
<= 2*maximum_residual = 0.10 m plus the existing proximity gate). The unchanged
5 cm RMS test and 60% overlap test apply to those inliers, with >=35 required.
Raw RMS remains logged; overlap counts inliers over ALL finite input returns.
Observability/covariance come from the polished system, and a newly revealed null
mode is restored to the synchronized odometry seed instead of retaining outlier-
induced drift. This changes outlier handling, not map/controller margins.
Captured scan replay now validates at 0.01254 m inlier RMS / 0.95291 overlap, with
raw RMS still 0.05473 m. Broad wall-spacing mismatch remains rejected by RMS;
an outlier majority fails overlap. **251 functional tests passed**, one warning,
36.75 s; changed-file lint and Devkit build passed. Latest live validation pending.

The combined_inliers... live attempt mapped/stopped/saved without collisions but
was rejected by the old global 98% free-component heuristic: the closed circuit
held 97.933% of free cells, with a detached 1.035 m^2 patch beyond the end wall plus
small exterior fragments. Seed component was the same largest closed circuit.
The cutoff was NOT lowered. With a known observed-free start, corridor extraction
now selects that connected component explicitly, never joining exterior cells.
Unseeded calls retain the original ambiguity rejection. Border, single-infield,
free-reference, full-body, seam, self-intersection and steering gates remain.
Seeded replay on that unchanged map passes dense validation: length 46.947 m,
minimum clearance 0.19606 m, peak curvature 1.5213/m. Map hash is unchanged.
Evidence: that run's map_components.png and seeded_plan/.

**253 functional tests passed**, one warning, 37.99 s; changed-file lint and build
passed. Added regressions show seeded selection tolerates detached exterior
observations without mutating free cells, while a broken loop, an unknown start
or an exterior component without an infield still fails.

The seeded trial again passed all handoff phases and armed racing. It stopped
after ~24 m, zero collisions, with insufficient map overlap. Capture rejected_scan.npz
showed genuine gross mismatch, not another threshold-edge case. Independent Unity
evaluation (one initial SE(2) alignment; uncorrected sensor/root lever arm) showed
mapping pose error <=0.256 m but racing accumulated ~5 m forward error in a straight.
Heading stayed close. This localizer failure is NOT evidence of a broadly bad SLAM
map. See tracking_audit.png. Small per-packet corrections along a raster wall kept
pulling the estimated car backward, despite algebraic Hessian condition ~300-400.

Root-cause regression: raycast an ideal infinite parallel corridor against a 5 cm
raster. Algebraic-rank-only matching loses **2.4876 m over a 2.95 m motion**, even
though the scan is physically unchanged along that direction. Raster stair steps
produce fake normal-direction diversity. Matcher now computes
eta = lambda_min(sum(w*n*n^T)) / trace(sum(w*n*n^T)); eta<0.02 marks weak translation
even when the full position/yaw Hessian has formal rank. This is a direction/units-
independent geometry criterion (~8 degree RMS normal spread), not a track coordinate
or a steering tune. Solve strong translation + yaw, carry the weak direction from
odometry, and preserve covariance/quality gates. The same ideal-ray test now has
2.6e-5 m position error; both slope signs and a 0.7 rad rotated corridor pass.

New scripts/export_karto_scans.cpp exports actual saved LiDAR and odometry for
offline audits, with stride 3 matching the ROS frontend. No publishing or GT input.
On 472 saved scans, algebraic-rank-only replay accepts 345/472 and has 8.743 m p95
position difference from stored corrected graph poses; the direction-diversity
version accepts 470/472 (84 partial), p95 0.428 m, max 0.574 m. Stored graph poses
are an audit reference, not independent ground truth or live control inputs.
Evidence: recorded_scans_stride3.jsonl, normal_diversity.csv,
matcher_replay_comparison.json in the seeded run. This is not a fresh live lap result.

**254 functional tests passed**, one warning, 39.80 s; changed-file lint and build
passed. No speed profile or steering feedback changes accompany this localizer fix.
Latest live validation is pending in the current run above. Coasting gate can take
half an extra lap to find a clear constant-steering stop; reduce that delay later
using measured coast dynamics or a controlled slowdown, after tracking is verified.

Next: observe this fresh mapping/save/planning/localization/racing handoff. Retain
all final topology, footprint, steering and localization gates. If it fails, record
the exact phase and analyze while stopped. Do not claim end-to-end completion yet.

## Previous pause checkpoint (superseded by the resumed checkpoint above)

**User explicitly paused. Do not start a bridge, move the car, run further
experiments or change tuning until the user says continue.** All live children from
combined_loopguard_20261026T220813Z exited after the planner rejected its reference.
Car is stopped/disarmed; no active driving stack is expected. Verify processes on
resume. Runtime pointer remains `/tmp/combined_run_dir` (same directory). No further
physical reset has been requested after that completed attempt.

Latest progress and exact unresolved state:
- Mapping controller passed the ~150-degree hairpin, multiple Unity lap crossings,
  zero recorded collisions. Full view + 13 swept bicycle arcs are in mapping_gap.py;
  legacy gap_controller.py tuning was preserved.
- Automatic mapping -> coasting -> save graph/direct occupancy -> planning was
  demonstrated without user commands/reset. Racing has NEVER started on this track.
  Fresh save prefix: mapping/track_1793052549907286265. Plan initialization pose:
  [-0.5345700784, -0.2036720148, -0.3429725778], direction counterclockwise.
- Latest full functional suite before the newest planner change: **234 passed**;
  lint/build passed then. `minimum_curvature.py` now has a private curvature-
  restoration phase to permit intermediate steering-infeasible but footprint-safe
  steps, with a strict final steering gate. Synthetic regression was added to
  test_track_planning.py. Its targeted suite result was read at pause (exec 84112);
  inspect the test output before claiming the new change validated. Package build
  has NOT been refreshed for this newest planner change; full suite is pending.
- Offline raster experiments: scripts/replay_karto_dataset.cpp can render stored
  graph poses, raw odometry or local matching (loop closing disabled), optional
  travel cutoff, minimum pass count and map resolution. These are diagnostics, not
  the runtime pipeline. Existing compiled tool /tmp/replay_karto uses the latest
  switches; source is retained. Native helper can require includes from all direct
  /opt/ros/humble/include subdirectories, Eigen, and linking kartoSlamToolbox,
  boost_serialization, boost_filesystem, rclcpp and rcutils under patched overlay.
- Actual driven footprint samples intersected **zero occupied-wall cells**; ~0.1%
  touched unknown cells, causing ~11% of poses to have zero conservative clearance.
  No evidence supported a root-to-rear-axle frame mismatch. Serialized compete build
  rear axle z=-0.16, LiDAR z=+0.1133 relative to root, so configured LiDAR-to-rear
  distance 0.2733 is consistent. Wheelbase is 0.33, radius 0.059. No geometry or
  encoder conversion was changed based on this audit.
- Re-rendering recorded scans with min_pass_through=0 (at least one ray observation)
  preserves unobserved cells as unknown; 2.5 cm reference still failed. A 5 cm raster
  is physically motivated by 10 m * 0.25 degree ~4.36 cm beam spacing. In the
  5 cm/min-pass-0 replay, reference footprint passed but optimization could not
  produce a final steering-feasible path, including with the new restoration phase.
  These raster changes are NOT applied to runtime config: resolution remains .025,
  min_pass_through remains 2. Diagnostic maps under seed_audit/observed_once.yaml,
  observed_50mm.yaml; planner failure JSONs under *_plan/restoration_plan. Do not
  confuse these with a validated production map/route.
- A signed-field/center-projection restoration prototype was tried offline and
  failed; reference_repair.py was deleted completely. It is NOT part of the code.
  Component-seed topology relaxation was also fully reverted. Strict topology,
  footprint and final steering gates remain in production.
- Next useful offline step: inspect the optimizer termination/history (QP infeasible
  vs no validated descent) on the 5 cm replay, and determine whether a footprint-safe
  seed exists under current physical/margin constraints. Do not auto-arm or present
  a diagnostic seed as a valid racing route. No safety/localization margins have
  been reduced, and no steering-cap increase has been made. Avoid arbitrary tuning.

This historical pause ended when the user said continue; see the latest checkpoint.


**Current live session:** diagnostics/combined_loopguard_20261026T220813Z,
`/tmp/combined_run_dir`, supervisor PID 20668, exec session 39496. User reset and
selected Autonomous (reply consumed by this run). Stationary gates passed and
mapping began. **234 functional tests passed**, changed-file lint and package build
passed. No tests/builds/plots while enabled. The first sharp hairpin was already
verified in earlier runs, with multiple Unity lap crossings and zero collisions.
The complete mapping->planning->racing handoff is still NOT simulator validated.

Since the previous checkpoint:
- Native Karto edge patch verified independently (0/122 -> 122/122 occupied wall
  cells) and live stationary agreement 1.0. Source overlay installed in
  /tmp/slam_edge_ws; use scripts/run_map_and_race.sh to select it.
- Direct cached-grid PGM/YAML save replaces the failed external Nav2 saver helper.
  Round-trip unknown/occupied/free, rotation and overwrite tests pass. Live direct
  export succeeded in combined_handoff_20261026T213939Z.
- Completion now uses sensor odometry rather than map-corrected pose. Map graph
  corrections cannot fabricate travel or abort the session. First 2 m of settled
  route poses provide return anchors for an initially angled car. Recorded odometry
  replay recognizes first closure at 44.59 m; old map-pose completion missed it and
  let extra laps accumulate.
- Independent Unity evaluation showed local odometry error ~0.408 m after one full
  lap, yaw error -0.0175 rad; no >0.2 rad yaw error in the recording. The much larger
  map divergence is in SLAM's global corrections. Offline saved-data replay of 696
  scans with local matching and loop closure disabled stays within 0.553 m of odometry;
  toggling scan barycenter produced identical results, so that parameter was NOT
  changed. The live loop-closure map was badly distorted and rejected by geometry.
- SLAM association guards now search within 0.75 m, coarse max variance 0.5,
  coarse/fine responses 0.7/0.8. These retain loop closure and need live validation;
  they prevent treating neighboring parallel track legs as unqualified revisits.
- Offline replay helper scripts/replay_karto_dataset.cpp reproduces local/odometry/
  barycenter maps from .data, optionally truncating by traveled distance. Diagnostic
  outputs are under old combined_handoff.../replay, not production maps. Multi-lap
  local maps show ~8-9% detached free fragments; the first-lap crop has 99.94% of free
  space in one component. Seed-based component exclusion was explored then fully
  reverted: strict existing topology gates remain unchanged.
- Old first-lap replay still failed the existing corridor reference footprint/steering
  gate (peak kappa ~3.50/m, min body clearance 0). No unsafe route was exported. If
  the fresh map passes topology but planner fails similarly, investigate a generic
  feasibility-restoration seed in minimum_curvature before racing. Do not reduce
  footprint margins, pretend the old diagnostic map is valid, or auto-arm a bad path.



**Current live run:** diagnostics/combined_hairpin_20261026T212955Z,
`/tmp/combined_run_dir`, supervisor PID 19355 (exec session 70018). User reset and
reconnected Unity. Patched SLAM passed full stationary health before mapping began.
At ~26.4 m mapped travel, Unity heading changed approximately 145 degrees through
the first hairpin, zero collisions, map agreement 1.0, driver still healthy/driving.
This verifies the first hairpin, NOT a complete map/racing handoff. Continue observing
without running builds/tests/plots while enabled. Full functional suite **231 passed**,
changed-file lint and package build passed before this run.



**User resumed.** New combined attempt has not started yet. User challenged the
SLAM diagnosis, so the maximum-edge hypothesis was tested independently before
retaining a dependency patch. Native `scripts/test_karto_raster_edges.cpp` uses
perfect synthetic scans of two parallel walls, directly through Karto 2.6.10, with
no controller, odometry, TF or simulator. Original installed header: width 405,
height 56, positive-wall occupied cells **0**, negative-wall **122** (test fails).
Only adding one cell to each `ComputeDimensions` extent: width 406, height 57,
positive **122**, negative **122** (same test passes). This proves the SDK raster
edge defect; the live map-health fix remains to be validated separately.

The algorithm rounds both size/resolution and world-to-grid indices. At the maximum
wall, index=round(size/resolution)=allocated dimension, outside the valid 0..N-1
range. The corrected inclusive extent is round(size/resolution)+1. It adds storage,
not an invented obstacle or relaxed scan-quality gate. Original min_pass_through=2
and occupancy_threshold=0.1 remain unchanged.

Reproducible source-only patch: `scripts/patch_karto_bounds.py`. It validates exact
source expressions and refuses an unexpected header. Isolated source workspace
`/tmp/slam_edge_ws`, upstream tag 2.6.10, archive SHA256
1a69a6db1473e4c2cabe34e3fd38186fcde3f5bacf00e5e9fcfa0b6b43263303.
Header SHA before 277fd3ddbb4c655408660e7bab8ff39f49875af709bd7a83ff3d029190d44052,
after 3a91277a6fb16bd5796f41d484c2d405384f9bcfef6956f90511fa7c4391512c.
The system ROS package is unchanged. Source rebuild is in progress (exec session
89972). Source the resulting overlay before the Devkit runtime and verify package
prefix/library paths. This colcon version does not accept --allow-overriding; omit
that option. Docker cannot reach GitHub after Wi-Fi changes, but host PowerShell
successfully fetched the versioned tarball from codeload.github.com and docker cp
transferred it. No insecure networking workaround was used.

User reset Unity to the new start and selected Autonomous during this build. Announce
bridge availability when the rebuilt combined stack starts. Do not run builds or
numerical checks once driving begins. The two-phase live acceptance remains open.

The first moving attempt (combined_20261026T191222Z) revealed an actual partial-
geometry prior feedback bug: zero wheel motion was rejected in favor of stale
predicted scan velocity, which then propagated false distance in parallel walls.
Fixed: combined-mode motion prior explicitly prefers fresh bracketed encoders,
including zero; dependent partial scan speed cannot reject its own wheel source.
Regression `test_partial_geometry_cannot_keep_moving_after_wheels_stop` passes.
The fix and related tests passed (27 tests), lint/build passed. Earlier broad suite
passed 224 tests; full suite after this final fix is pending (expected +1 test).

Latest evaluation recording now includes mapping controls, sensor states and Unity
truth for independent evaluation, without using truth for control. During the latest
~8-second movement, aligned travel was consistent: Unity y moved ~3.158 -> -5.773 m
(~8.93 m), odometry x ~0 -> 9.18 m, rather than the previous fictitious 120 m. Wheel
scale remains frozen at 0.060904365472696495; no evidence yet supports changing it.
Remaining blocker is initial SLAM occupancy: only one of the two long parallel walls
is marked occupied, so agreement stays ~0.5. Padding queries outside the cropped
raster fixed a real edge-distance case, but did NOT fix this single-wall occupancy
issue. Inspect SLAM's raster extent / boundary-cell handling and min_pass_through
before another drive; do not silently lower racing localization quality gates.
The latest bootstrap trial moved the car along the starting straight and stopped;
request/reset or use a verified clear current pose as appropriate after resume.

Actual simulator is now the **compete** Windows build, not the earlier practice
build: C:/Users/alexr/Downloads/autodrive_simulator_compete_windows/autodrive_simulator/
AutoDRIVE Simulator.exe. Computer-use skill was read and Unity was inspected through
`@oai/sky` (no clicks performed). Node REPL has sky/apps/unityWindow/unityState bindings;
refresh window state before any future input. Last screenshot showed Autonomous and
Disconnected. The frame rate and simulator clock were live. Goal remains incomplete.

Historical implementation and trial details follow; current pause overrides any
older instruction below to start driving.


The user resumed after switching Wi-Fi. The one-invocation implementation is built:
`ros2 launch autodrive_roboracer map_and_race.launch.py`. Live session pointer is
`/tmp/combined_run_dir` in `roboracer-feature1-live`; current root is
`diagnostics/combined_20261026T191222Z`. It has entered mapping at ~1.5 m/s with
~99% scan/map agreement. End-to-end handoff and pace progression remain unvalidated
until the run finishes. Do not run tests/builds/planning externally while driving.

Automated evidence: 224 functional tests passed after partial-geometry support;
latest startup-gate changes passed four targeted transport/orchestration tests and
changed-file lint. Package rebuilt. Initial stationary attempts never moved and
exposed two track-independent startup assumptions:

1. A long parallel-wall start is rank-deficient for LiDAR forward motion. Combined
   mode now enables partial ICP only with calibrated, timestamp-bracketed wheel and
   IMU inputs. It fits the two observable modes and carries the unobservable seed;
   weak-mode covariance is inflated. Default standalone matcher still rejects full
   degeneracy. Partial matches never update wheel conversion. A short scan queue
   allows same-packet IMU/encoder callbacks to arrive before fitting.
2. SLAM's first raster had only one wall above its occupancy threshold. The combined
   mapping driver bootstraps for at most eight seconds with LiDAR/wheel/IMU checks,
   then requires full map agreement. The actual successful bootstrap took ~2.5 s.
   Disabling the map gate while enabled is rejected by its service. Raster query
   padding also fixes finite wall distances just outside a tightly cropped grid;
   it does not modify map occupancy or planning free-space semantics.

The bridge/frontend/EKF remain alive through normal handoff. After sensor-based
return position/heading and adequate travel, the car coasts to rest, mapping driver
exits, occupancy/SLAM graph save completes, SLAM exits, geometry is planned once,
and static localization starts at the stopped mapped pose. Odometry is not reset.
Both drivers use `/race_driver` exclusively, with no overlapping publishers. Racing
starts at 2 m/s and increases at most 0.5 m/s after two clean full route lengths,
up to 5.5 m/s, then stops after 20 full racing lengths. A fault/save/planning failure
keeps it stopped; no hidden reuse of the old track map is allowed.

Algorithm notes: point-to-line normal equations use H = J^T W J. Near-zero H
 eigenvalues identify unobservable directions. Partial fitting projects the residual
correction onto observed eigenvectors; wheel/IMU prediction supplies the remaining
motion, with high covariance rather than fabricated scan certainty. Return detection
uses driven distance, departure/return radius and heading, not corner IDs or a lap
timer. Signed traversal area selects direction on any simple closed track. Pace
qualification measures complete unwrapped route lengths; a missing/rejected tracking
interval prevents a pace increase without itself stopping the low-level controller.

Prior-track evidence follows:


- **Goal remains actual ~5 s Unity laps.** Validated grip-aware baseline:
  `drive_grip_v1`, 17 crossings, zero collisions, best **7.3007002 s**.
  Current controller is pure pursuit with the saved path, not validated dynamic NMPC.
- Preserve `config/racing_grip_profile.yaml` speed-profile parameters, map and body
  clearance while comparing the generalized offline time-optimized path.
  Candidate `planning_lap_time_v5_rate075` predicts 6.629 s versus 6.965 s source;
  these are model predictions, not measured lap times.
- Steering slew now uses elapsed physics time. Fresh wheel speed is no longer
  overridden solely by a low LiDAR motion estimate. The resulting baseline recorded
  five crossings without collisions or faults, best **7.6086001 s**.
- The candidate then recorded six crossings without collisions, best **7.8365998 s**,
  but ended in a tracking/clearance stop. Its encoder conversion drifted from
  0.059569 to 0.066612; evaluation-only Unity speed was about 88% of wheel speed.
  This comparison does not establish which line is faster with stable calibration.
- **Implemented, awaiting live validation:** racing freezes the saved LiDAR-derived
  encoder conversion at 0.06090436547 m/unit. Mapping can still refine calibration.
  Geometry calibration must not silently absorb tire slip or scan bias during racing.
  Repeat baseline and candidate with identical units and unchanged profile settings.
- Use physics-time mode and one actuator owner. No builds, fits, plots or numerical
  benchmarks while driving. Runtime pointer: `/tmp/pace_run_dir` in
  `roboracer-feature1-live`. Latest details and evidence are appended below.
- **Paused at user request after the stable-calibration comparison.** The new line
  completed eight crossings, zero collisions/faults, best **7.426600 s**, rolling
  median **7.443600 s** versus baseline median **7.788100 s** (4.42% faster).
  All 212 functional tests, changed-file lint and package build passed. Car disabled
  and stationary; do not restart driving until requested. A different track needs a
  new map, corridor and planned path; the current saved geometry is track-specific.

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

## Pace optimization iteration (2026-10-25, active)

User instruction: maximize tested pace and optimize runtime/tracking first. Keep the
saved geometric route unchanged until approximately 6-7 s laps are achieved, unless
the route itself is demonstrated to be the bottleneck. No geometric path optimization
has been run in this iteration. New velocity envelopes and local MPC predictions are
separate from the saved `path.npz`.

### Baseline and controlled experiments

The final previous tracker, restarted from Reset, completed a **1.0 m/s lap with zero
collisions** and no intermediate health/obstacle stops. Output:
`diagnostics/pace_20261025T054759Z/pace_1_0/`. Completion was reported as
`lap completed plus closure overlap`; the recording included 5 seconds of stopping.
Unity's first lap timer included time standing at the start (78.8283 s), so it must not
be presented as a rolling racing lap time. `validate_mapping.py` now records current,
last and best simulator lap times, supports multiple consecutive laps with `--laps`,
and terminates promptly after controller faults/external experiment stops.

`summarize_pace.py` separates consecutive rolling crossings from the first standing-time
lap and reports wall-clock crossings, official simulator times, collision deltas,
tracking/speed and solver statistics. Runtime tuning profiles are saved with each
recording. A higher requested pace is not automatically a validated faster lap.

### Fixes needed for faster tracking

1. **Reachable reference timing.** Previously the preview advanced at target speed even
   at standstill. It now starts with measured speed and the previous speed command,
   uses the acceleration/coasting-limited speed response, and includes queued input
   delay. The speed objective still requests the full feasible envelope; only its
   spatial phase advances at physically reachable motion:
   `s_next = s + (v + v_next)*dt/2`. This prevents an unattainable launch reference.
2. **Explicit delayed inputs inside MPC.** The state is extrapolated from sensor time
   to current time only. Earlier future-actuation extrapolation could move the safety
   supervisor into an uncertain future pose and produce false current-clearance stops.
   Queued commands now enter the horizon itself. For delay `D=(d+f)*dt`, the effective
   control is `(1-f)*u[k-d] + f*u[k-d-1]`, using timestamped already-published commands
   for negative indices. State sensitivities and grip checks use the same delayed
   inputs. The delay includes the expected solve interval, separately from measured
   transport/response lag. It is still a provisional timing model.
3. **Kinematic model option.** The low-speed steering calibration is better grounded
   than the unlearned tire stiffnesses. `model_mode=kinematic` predicts rear-axle
   no-slip motion: `psi_dot = v*tan(delta)/L`, expressed at the CoM with
   `v_y_COM = l_r*psi_dot`. The nonlinear steering lag, speed servo, input queue,
   friction-circle limit and full-body constraints remain. The blended dynamic model
   is retained for identification/comparison. High-speed sideslip can invalidate the
   kinematic approximation; successful fast laps, not its simplicity, establish use.
4. **Soft uncertainty buffer, hard physical clearance.** The conservative profile
   still enforces the full 0.06 m safety + 0.10 m localization margin. The experimental
   racing profile may spend up to 0.08 m of the localization allowance, with a strong
   quadratic/linear slack penalty. Preferred margin remains 0.16 m; hard conservative
   SDF body clearance is 0.08 m. Physical safety allowance is never spent. Constraints
   are `d_body + slack >= preferred`, `d_body >= hard`, and `0 <= slack <= 0.08`.
   This permits steering back into the preferred corridor instead of making a known,
   physically recoverable initial state mathematically infeasible. The unchanged SDF
   also subtracts its map-grid uncertainty bound. Logs report preferred-margin use;
   a physical clearance violation is still rejected. This is an explicit simulation
   racing tradeoff, not evidence that localization uncertainty disappeared.
5. **Constant-cost obstacle preview.** The old checker generated dense car bodies
   across the entire braking distance, becoming increasingly expensive with `v^2`.
   The new checker queries finite LiDAR returns against the precomputed route tree
   and a conservative body/curvature-inflated tube. Arc-distance checks handle the
   seam and a stopping distance longer than a lap without repeating the loop.
   Runtime work is bounded by the LiDAR return count. It remains a stop checker.
6. **Midpoint validation.** Candidate bodies are now checked at nonlinear model
   midpoints as well as shooting nodes. A regression verifies rejection of an
   obstacle between two otherwise collision-free high-speed node footprints.
7. **QP accuracy and recovery.** ADMM penalty/adaptation and polishing were tuned on
   the recorded failing launch. Most solves remain short; a cold QP may use 20 ms.
   One additional linearization is allowed for a small feasibility defect within the
   original solve deadline. No result bypasses nonlinear hard-clearance validation.

### Pace experiment controls and remaining identification

The old 2 m/s racing ceiling is removed; 12 m/s is configuration/model capacity, not an
automatic speed request. The mapping controller retains its 2 m/s default ceiling.
Pace, lateral acceleration, grip fraction, throttle cap/rise and model parameters are
explicit configuration. `controller_config` selects a saved tuning YAML at launch.

The tracker accepts live `pace` increases of at most 0.5 m/s while healthy, preserving
the path object and speed-loop state. Decreasing pace or changing model parameters
requires disabling/restarting as appropriate. `ramp_pace.py` is a bounded experiment,
not a mission-state machine: it never arms the car or publishes actuators. It joins
gently, asks for two lap crossings and sufficient distance per stage, and requires
stable current tracking before each increase. Faults or a sustained health pause stop
the experiment. `restart_racing_controller.sh` verifies the explicit PID before
replacing only the driver, preserving localization and exclusive ownership.

The experimental YAML uses generous **assumed** grip/lateral ceilings so progressive
pace trials can discover practical tracking limits. A configured friction value of
3.0 is not a measured coefficient. Achieved lateral acceleration is a lower-bound
observation, not identification of peak friction. Coast/acceleration and tire response
still require recorded-data validation. Do not label the fastest requested setting
as the fastest clean setting; retain the best demonstrated lap and its complete YAML.

### Current-time state correction and next simulator gate

The 1.5 m/s experiment completed a circuit but developed steering oscillation on the
next straight and stopped without a collision. It does **not** validate sustained
1.5 m/s racing. The latest launch from that stopped, displaced pose was also rejected;
a reset to the start is required before evaluating the correction below.

The controller previously combined an old odometry pose with the newest steering
sample, then extrapolated them together. This introduces a phase error into feedback:
`x(t + age) = integrate(x(t), delta(t), applied_command_history)` requires steering
at the same initial time as the pose. A timestamped steering buffer now interpolates
that historical angle, propagates the pose with already-issued commands, and refreshes
the steering state at current time. No future sample is retroactively inserted into
an old state. A second defect rounded every extrapolation interval up to 25 ms; the
last RK4 step now uses its actual remaining duration, including submillisecond ages.

The EKF now predicts to current time and retains 0.5 s of state history so delayed
scan poses can be fused by rolling back and replaying measurements. These are the
documented `predict_to_current_time`, `smooth_lagged_data`, and `history_length`
options in the [ROS Humble filter implementation](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/src/ros_filter.cpp).
A real C++ EKF transport regression uses delayed synthetic pose/velocity packets and
checks current output age and position accuracy. Together with the MPC and pace tests,
31 targeted checks passed before deployment. This establishes software behavior;
fresh simulator laps must establish whether it fixes the oscillation.

The geometry remains unchanged: path SHA256
`D47B2393CFE6FDE1418AA3CDE14C1534E2EFB926519CDD8DC27E82754978ECC8`.
Next step: test the geometric tracking comparison described below on the same path.
The 6–7 s lap goal remains unachieved and unvalidated.

### Latest bug fixes and comparison (2026-10-25)

- The EKF's output timestamps were fresh, but its yaw estimate resisted rapid changes.
  A recorded maneuver had raw scan yaw RMS error 0.0037 rad versus fused yaw 0.0383 rad,
  peak 0.195 rad. Increasing yaw/rate process noise reduced replay RMS to 0.0157 rad.
  A separate full-lap replay scored 0.0345 m position RMS, 0.0178 rad yaw RMS, peak
  0.0768 rad. Process noise is model uncertainty, not permission to claim precise IMU
  measurements: `P_prediction = F P F^T + Q`; larger yaw/rate Q lets a credible new scan
  correct a changing heading sooner. A new real-EKF reversal regression checks this.
- The first MPC input change used the 0.10 s shooting interval despite the 0.05 s
  command timer. It now uses `control_period`; later horizon changes use `dt`.
  Thus the first steering change is bounded by `steering_rate * 0.05`, not twice that.
- Rapid steering fits in a short bag suggest approximately 0.16–0.17 s receipt-to-
  feedback delay, feedback gain around 0.49 per normalized command, and a shorter
  response pole than the old prior. These are provisional fits, not full dynamics
  identification. The damped trial used command gain 0.48, steering pole 0.02 s,
  steering rate 1 rad/s, and greater input-change cost. RK4 now resolves a quicker
  steering pole instead of integrating it with an inaccurate large step.
- `responsive_drive` reached the first bend at 1.5 m/s but collided after infeasible
  MPC results and a coasting stop. `damped_drive` completed one circuit, collision
  delta zero, then stopped on circuit two after a pause and infeasible predictions.
  Peak filtered speed was 1.78 m/s; tracking RMS 0.055 m, actual-travel RMS 0.085 m
  under one initial-pose alignment. No consecutive rolling lap time was established.
  The damped run's solve median/p95/max were 38/60/116 ms: deadlines still matter.
- A position/velocity process-noise comparison improved a 22 s replay from 0.0384 m
  to 0.0319 m position RMS, but worsened peak yaw error. **Not deployed**: this does
  not justify another live tuning change.

`tracking_backend=pure_pursuit` is an explicit comparison using the same frozen path,
localization, measured-speed PI, bridge watchdog, current-body and obstacle guards.
It creates no optimizer process. The target arc distance is `0.6 + 0.35*v` metres;
with rear-frame target `(x_t,y_t)`, curvature is `2*y_t/(x_t^2+y_t^2)` and steering is
`atan(wheelbase * curvature)`. Steering and speed requests retain rate limits.
This circle construction follows constant-radius sections exactly with perfect state;
longer lookahead smooths noise but can cut curvature transitions. It has no MPC future
footprint constraint, so a comparison lap and progressively raised limits are still
required. A delayed, noisy numerical circle regression passes; that is not Unity proof.
MPC remains available as the default backend for controlled comparison.

### Requested parameter learning across laps — recorded plan, not active

The user requested automatic parameter learning on 2026-10-25, explicitly permitting
deferral while bugs are being fixed. Do not let an estimator absorb timing bugs or
incorrect units as learned vehicle dynamics. Implement this next once repeated clean
laps and stable sensor/control timestamps are available; the current trial parameters
remain saved, explicit priors. This adds parameter adaptation to Feature 8; it does
not claim Feature 11's full mission state machine is implemented.

1. **Identify per lap, apply between laps first.** Keep synchronized command, feedback,
   encoder, LiDAR motion, IMU, slip/quality flags and collision/reset epochs. Fit steering
   gain/delay/time constant, throttle-to-speed response, acceleration and zero-throttle
   deceleration. Use actual sample intervals, not an assumed ROS callback frequency.
   For example `delta_next = exp(-dt/tau)*delta + (1-exp(-dt/tau))*g*u(t-delay)`.
   Fit delay on a bounded grid and the other parameters using robust regression.
   Coasting samples must actually have zero throttle and exclude collision/reset data.
2. **Require excitation and held-out laps.** Straight steady motion cannot identify
   steering gain or grip. Require enough turns and acceleration/coasting transients,
   inspect confidence intervals and residual autocorrelation, and evaluate candidates
   on separate complete laps. Splitting adjacent overlapping windows is insufficient.
   Retain priors for unidentifiable parameters rather than inventing values.
3. **Bound updates and retain rollback.** Save a versioned model plus source bag hashes,
   units, fit uncertainty and held-out error. Activate a bounded update only between
   laps after validation, then compare prediction residuals on another lap. Regressing
   residuals, tracking or clearance restore the last validated model and pace.
4. **Online refinement later.** Recursive least squares can update identifiable linear
   coefficients with forgetting: `K=P*phi/(lambda+phi^T*P*phi)`,
   `theta=theta+K*(measurement-phi^T*theta)`,
   `P=(P-K*phi^T*P)/lambda`. Gate updates on sensor health, excitation and valid timing;
   project parameters onto physical bounds. This is cheap, but biased inputs/noisy
   regressors can produce confidently wrong fits, so independent lap checks remain.
5. **Grip is a separate gate.** `abs(v*yaw_rate)/g` on a clean turn establishes achieved
   lateral demand, not maximum friction. Maximum grip and combined-slip/tire stiffness
   need controlled increasing excitation, slip evidence, speed/steering calibration,
   and held-out prediction. Keep a conservative speed envelope until that evidence
   exists. Do not automatically increase grip from a clean lap alone.

Acceptance: recover known delay/gain/time constants from noisy synthetic variable-rate
data; reject constant-input, reset and bad-localization samples; demonstrate lower
held-out lap prediction error; prove bounded activation and rollback; verify that no
estimator reads simulator world pose for control or silently increases pace.

## Current iteration: isolate steering/control from localization

User constraint: **keep the calculated path and physical clearance unchanged**. Improve
odometry/localization and control so close-wall driving is possible. No new line,
centerline substitution or clearance increase was made. The path SHA256 remains
`D47B2393CFE6FDE1418AA3CDE14C1534E2EFB926519CDD8DC27E82754978ECC8`.

### Verified comparison evidence

Recordings are under `diagnostics/pace_pure_20261025T134840Z/`:

| Configuration | Evidence | Limitation |
|---|---|---|
| Pure pursuit + SLAM Toolbox localization | `drive_1_5`: two circuits, zero collision delta; simulator rolling lap 21.7847 s | 2 m/s later hit clearance guard after false obstacle interruptions |
| Pure pursuit + direct scan-to-map localization | `drive_scan_map_v3`: two crossings, zero collision delta; rolling lap 18.0657 s | Started partway round the loop; first crossing includes standing time |
| Same direct localization, pace ladder | `drive_scan_map_fast`: completed the 2 m/s stage; rolling lap 15.1385 s, then raised to 2.5 m/s | 2.5 m/s failed in the right bend and registered a collision; it is not a validated pace |

Pure-pursuit calculations are roughly 1 ms per update. A completed stage is not the
requested 6–7 s outcome: that goal remains unachieved. Record official simulator and
wall-clock crossing times separately. The first lap's standing time is never a racing
result. The fixed-pace experiment helper now requires full lap evidence even when its
initial pace already equals its ceiling; an early 4 m joining segment no longer counts.

**Steering cap audit** ([plot](diagnostics/pace_pure_20261025T134840Z/steering_cap_audit.png)):
the selected profile limits physical steering requests to
0.35 rad, with gain 0.48 rad per normalized command, so commands are bounded at about
0.729. Slew is 1 rad/s, or 0.05 rad per 50 ms refresh. In the failed 2.5 m/s segment,
maximum requested angle was **0.303974 rad** and maximum observed command step was
**0.045091 rad**. Neither cap was reached. Ten angle-capped samples occurred during
the earlier 1.5 m/s launch/recovery, not in the failed fast corner. Thus removing the
cap alone does not explain that failure; higher-speed authority still needs evaluation.

### Transport and stop/resume fixes

- A reliable controller odometry subscription delivered about 12 samples/s at roughly
  230 ms median header age, despite the EKF publishing fresh 30 Hz output. A depth-one
  best-effort subscription delivered about 29/s at 3 ms median age in the same live
  setup. This is observed transport evidence, not a claim about every DDS deployment.
  Header/receipt watchdogs remain enabled; status now records delivery age and counts.
- Headless mapping/racing disables camera decoding/publication and six visual wheel
  transforms. Default bridge parameters retain those visual features. Sensor mounts
  remain static TF, and the EKF remains the sole odom-to-base publisher.
- Mapped-wall rejection includes range-amplified angular registration error:
  `endpoint_error <= translation_error + 2*range*sin(yaw_error/2)`. Distant candidate
  obstacles need spatial corroboration in two distinct scans; repeating a control
  tick on the same scan cannot confirm one. Returns within 0.65 m bypass confirmation.
  The stopping preview includes another 0.20 s for confirmation. A 495-scan static-track
  replay flagged 30 obstacles with the old rule and zero after the new gates; synthetic
  free-space obstacles still trigger. This uncertainty band cannot prove absence of
  small obstacles inside it. It changes evidence classification, not route clearance.
- Brief tracking pauses coast at zero throttle while retaining the last validated
  steering for at most 250 ms with fresh local sensors. Latched stops, collision/reset,
  stale local data and lease expiry clear it. This is a bounded transient response,
  not a guaranteed braking trajectory. Resume uses measured rolling speed and remains
  capped by the planned velocity. A discovered speed-request ratchet was fixed and
  regression tested; a 1.5 m/s profile cannot request 2.2 m/s because of overspeed.

### Scan-to-map localization and why odometry alone is insufficient

`localization_backend=scan_to_map` selects `map_localization_node` **instead of** SLAM
Toolbox localization. Mapping still uses SLAM Toolbox. The saved map and wall KD-tree
are loaded once. A new scan is fitted to observed occupied wall surfaces with robust
point-to-line residuals:

`r_i = n_i^T * (R(yaw)*p_i + translation - q_i)`.

Gauss–Newton solves a 3-by-3 weighted normal system. Huber weights reduce isolated
outliers; overlap, residual, conditioning and innovation bounds reject unreliable fits.
Parallel walls cannot certify longitudinal position: the normal matrix's weak direction
is rejected rather than reported as a precise pose. The prior comes from relative
sensor odometry, and the map removes its drift. This retains the selected sensor-based
mapping/localization architecture; no simulator position enters the estimator.

Observed occupied cells are separate from unknown cells. Unknown remains blocked for
planning/collision checks, but is not invented as a physical wall for localization.
The static occupancy map is published once with transient-local QoS, avoiding repeated
raster copies and distance-field rebuilds. Only the selected localizer owns map-to-odom.

The recorded SLAM stamped-pose update delay was 120 ms median and about 386 ms p95 in
one corner recording. Direct matching typically took 3–20 ms with roughly 20–50 ms
scan-to-result age in live samples. This is a measured comparison, not a real-time
guarantee. Both global poses and TF must be associated with their acquisition time;
SLAM Toolbox's `/pose` carries the scan stamp ([Humble implementation](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)).

An offline direct-match audit improved heading but did **not** improve absolute position
RMS under the original fixed map-origin alignment (about 0.128 m for both methods).
Do not claim that raw scan matching fixed all global map accuracy. Its benefits in the
live comparison were timely map checks and smaller discontinuous corrections. Original
map-frame calibration/deformation remains a separate uncertainty.

### Coherent controller state — current simulator gate

The optional `state_source=map_pose` anchors the control estimate to one timestamped
scan-matched **rear-axle map pose**, then propagates measured wheel speed and applied
steering through the short interval to now:

`x_dot=v*cos(yaw)`, `y_dot=v*sin(yaw)`, `yaw_dot=v*tan(delta)/wheelbase`.

The last integration step uses its exact remaining duration. Steering history is
interpolated at the corresponding motion time; stale/missing measurements are rejected.
The MPC/plot interface converts rear axle to CoM once. This avoids composing a held
global correction with a differently revised EKF state. At high slip this short-term
kinematic observer needs learned dynamics; it is not claimed as a complete tire filter.

Obstacle checks and the map-agreement monitor now pair each scan with the exact matched
pose sharing its header. They no longer evaluate that old scan against a newer global
correction. A rejected scan does not immediately erase a recent accepted localization;
the last correction can be held only within the existing 0.3 s sensor-age bound.

Causal replay predictions were scored against later scan-map poses used only as an
evaluation target. On `drive_scan_map_fast`, yaw RMS improved 0.02684 -> 0.01521 rad;
position RMS 0.04467 -> 0.04139 m. On held-out `drive_scan_map_v3`, yaw RMS improved
0.01672 -> 0.00969 rad; position RMS 0.03421 -> 0.02866 m. These establish better
inter-scan consistency, not independent ground-truth accuracy or a completed faster lap.

The explicit `encoder_calibration_file` can restore a LiDAR-derived metric conversion
with <=5% relative spread, preventing stationary startup from needing new motion before
wheel speed exists. It remains an online-refined seed, not a hardcoded radius/gear
assumption. `config/encoder_calibration.json` preserves the source recording; the
observed scale can continue updating on accepted straight-motion windows. Other learned
vehicle parameters remain deferred per the plan above.

Negative experiment: actuation-pose preview in pure pursuit worsened the delayed-plant
ellipse RMS (0.0168 -> 0.0545 m) and the actual-path numerical benchmark. It was removed,
not deployed or hidden by weakening its acceptance test. Sensor-only steady-turn data
showed near-kinematic yaw gain at tested speeds; they do not identify maximum grip.

Automated evidence before the current simulator gate: **161 tests passed**. Next step:
fresh startup with `racing_pure_pursuit.yaml`, explicit encoder calibration and direct
scan-map localization; verify stationary inputs, then two 1.5 m/s crossings and a
bounded pace ladder. The new coherent state is implemented and replay-tested, with
simulator validation still pending. Stop/record failures and retain the best demonstrated
profile; do not promote the 2.5 m/s failed setting.

### Continuous scan prior and pace trial (2026-10-25)

`drive_raw_prior_v2` completed five lap crossings with **zero collision increments**.
Its best rolling simulator lap was **11.3189 s** (15.7207 s wall time); the previous
best demonstrated rolling lap was 15.1385 s. Unity is running slower than real time,
so simulator and wall times are reported separately. The ladder requested 3.0 m/s
but stopped on persistent localization rejection; this is not a validated 3.0 m/s
profile. Path SHA256 remains `d47b2393cfe6fde1418aa3cde14c1534e2efb926519cdd8dc27e82754978ecc8`.
No corridor, body-clearance, steering-cap or map-innovation limits were widened.

The raw scan prior avoids EKF trajectory-revision jumps, but the recording exposed
another specific bug. A repeated scan produced zero scan velocity. At acquisition
1792944850.552 s, the next scan represented about 0.38 m of motion over 0.135 s.
ICP failed from the zero seed; fallback integration also used zero, permanently
losing that displacement. Subsequent map fits needed a ~0.38 m correction, exceeding
the existing 0.15 m innovation gate. Ground truth was used only to diagnose this.
Offline replay of that pair converges with a 2.8 m/s seed (0.00071 m residual),
where the zero seed reports `unstable scan correction`.

The scan frontend now seeds forward displacement from timestamp-bracketed encoder
positions when a metric calibration exists:

`delta_s = encoder_scale * ((L_end-L_start)+(R_end-R_start))/2`.

It retains the existing lateral/angular motion estimate and gyro consistency gate.
ICP still independently determines whether a scan measurement is accepted. A rejected
scan carries this same wheel-informed motion only as an uncertain prediction, with
increased covariance; it is not published as an accepted LiDAR observation. Missing,
unbracketed, uncalibrated or implausibly fast wheel evidence falls back to the prior
scan velocity. Wheel slip and calibration drift remain limitations. Repeated scans
can still distort instantaneous scan velocity; this change prevents that zero from
also erasing independent wheel evidence in the next motion guess.

**Automated:** 164 functional tests passed; colcon build passed. The repository's
copyright-template test fails on existing/package-wide missing notices and is not
counted as passing. The functional run excludes the three template lint tests;
targeted style checking is recorded separately. Added regressions cover a zero scan
velocity with moving wheels, unavailable/unbracketed calibration evidence, and an
implausible encoder jump. The evaluator now requires the complete stationary-ready
condition before arming, including collision telemetry and speed below 0.15 m/s.

**Current simulator gate:** after user reset, restarted the sensor frontend with the
saved LiDAR encoder seed, reset EKF, restarted frozen-map localization at [0,0,0],
and replaced the disabled pure-pursuit process. `drive_wheel_prior` and
`ladder_wheel_prior` record the bounded ladder. Final evidence is appended below.

The wheel-prior trial subsequently completed **seven crossings, zero collisions**,
reaching 3.651 m/s. Pure-pursuit calculation time p50/p95/max was
0.739/1.942/16.340 ms. Its best rolling simulator lap was 13.6279 s (13.8360 s
wall time), so the earlier 11.3189 s remains the overall best; increased requested
pace alone is not proof of improvement. `drive_wheel_prior/actual_vs_planned.png`
shows the unchanged route and travelled trajectory. Ground truth uses one initial
SE(2) alignment for evaluation only; it is not a control input.

This trial stopped because encoder calibration's noisy candidate window exceeded
15% spread and set the conversion to unavailable. Map localization remained valid.
Restored calibration now has an explicit update policy: candidate spread <=5% and
candidate within 10% of the restored reference. Otherwise retain the last accepted
conversion, reject that proposed learning update, and expose candidate acceptance
in diagnostics. This avoids making a known geometric scale disappear during noisy
or slipping windows. The wheel-versus-scan speed gate is unchanged; genuine slip
can still withhold speed. With no restored calibration, the original initial-learning
policy still withholds an uncertain scale. This is bounded encoder-scale adaptation,
not learned tire friction or a complete vehicle identification system.

**165 functional tests passed**, package rebuilt, targeted flake8 passed for the
changed odometry modules, motion-prior tests and replay utility. A second bounded
trial (`drive_guarded_learning`) tests this policy. In-place restart uses the last
accepted stationary sensor-map pose as its initial seed; reset/start seed remains
[0,0,0]. No ground truth was used for restart or control.

Final gate for this iteration: `drive_guarded_learning` completed **ten crossings,
zero collision increments**, and the 4.0 m/s ladder stage completed. Best rolling
simulator lap in that run was 12.6155 s; peak measured speed 4.1895 m/s. This is
bounded pace-stage completion, **not continuous high-speed validation**: there were
26 stale-wheel samples plus short pose/history gaps, and average moving speed was
only 1.894 m/s. The unchanged overall best remains 11.3189 s. An odometry-epoch fault
appears before arming during the deliberate component reset; it is retained in the
report rather than described as an in-drive fault.

A follow-up 3.0 -> 3.5 m/s launch (`drive_high_pace`) stopped on rejected map innovations,
with zero collisions. Its roughly 10 s partial segment proves no fast-lap result.
At rejection the frontend was tracking, scale ~0.05907 with 1.63% candidate spread,
and the map fit was still within residual/overlap limits but exceeded the innovation
gate. Thus wheel calibration retention fixes one failure without resolving all
high-speed pose consistency. Do not widen body clearance or unconditionally loosen
innovation gates to hide this. The car is disarmed; a Unity reset has been requested.

**Exact next step:** reset-start frozen-map localization, replay the failed fast-turn
scan/odometry pairs to distinguish local scan drift, repeated-update timing and map
shape error, and verify continuous wheel-speed output. Then address measured-speed
feedback's coast/recovery limit cycles using recorded plant evidence before another
pace increase. Keep the saved line fixed. Full friction/tire learning and 6–7 s laps
remain unvalidated; only bounded encoder-scale learning is active. The startup profile
still defaults to 1.5 m/s and disabled; experimental 4.0 m/s is not silently promoted.

After the next user reset, an additional narrow repeated-scan fix was added:
when the downsampled scan points are exactly unchanged and calibrated forward
wheel displacement exceeds 3 mm, retain the last unique scan/time rather than
publishing a new zero-velocity measurement. No LiDAR freshness is renewed by that
repeat. Stationary identical scans remain usable. The next unique scan is matched
across the actual unique-scan interval, subject to the same maximum interval and
quality gates. The test verifies both no baseline advancement and no fake accepted
scan. Physical acquisition time is still unavailable from Unity's packet format;
this is conservative duplicate rejection, not a claim to recover true sensor time.

**166 functional tests passed**, targeted style checks passed, and package rebuilt.
`drive_unique_scan` / `ladder_unique_scan` are the reset-start validation of this
last change. Frontend PID 5028, map-localizer PID 5051, controller PID 4320 at launch;
bridge preserved. These PIDs are session evidence, not reusable startup commands.

Rollback outcome: `drive_unique_scan` stopped at 2.0 m/s on map-innovation rejection,
zero collisions. Identical-scan suppression was therefore **removed**, including its
specific regression; retained suite rerun: **165 passed**. Symbol search confirms
`repeated_scans`, `repeated scan while wheels move`, and its test are absent from
production/tests. Colcon build, targeted flake8, script syntax and git diff checks
passed after rollback (the latter prints only existing CRLF normalization warnings).
The experimental frontend/localizer PIDs 5028/5051 were explicitly stopped, and the
controller enable service confirmed disabled. Bridge and disabled controller remain.
Corrected source/build is ready; frontend/localizer must be started at the next
physical reset. No driving trial is left running. The reset the user supplied before
`drive_unique_scan` has already been consumed by that test.

## Five-second lap objective: first-turn tracking and unnecessary stopping

The user now explicitly requests a **5 s simulator lap**, correcting outward first-turn
travel and avoiding stops for isolated bad measurements. This supersedes the earlier
6-7 s pace target. Retain the same geometric path/clearance. A collision cannot be
predicted with certainty: reject individual outliers, recover while state remains
usable, and stop when the remaining measurements cannot support control.

Current candidate fixes (172 automated tests passed before live trial):

1. **Time-aligned wheel validity.** Compare wheel and scan net displacement over
   the same 0.2 s interval, rather than averaged wheel speed against one scan increment.
   `v_w = scale * delta_encoder / dt`; `v_scan = Log(T_start^-1*T_end).x / dt`.
   Repeated scan packets no longer falsely imply that the whole interval was stationary.
   Both streams must bracket the interval; missing brackets produce no fabricated zero.
   Genuine moving wheels against stationary scans still fail the same disagreement gate.
   Limitations: scan displacement still has timing/model error; this is not slip proof.

2. **Three-scan map correction confirmation.** The normal 0.15 m / 0.08 rad innovation
   gate remains. A larger correction can be accepted only after three distinct scan
   fits agree on map-to-raw-odometry correction within 0.035 m / 0.015 rad, with residual
   <=0.02 m, overlap >=0.8, bounded correction <=0.4 m / 0.15 rad, and the original local
   search gates. Repeated packets cannot build confirmation. One bad fit cannot move
   the accepted frame. This is bounded local recovery, not global relocalization.

3. **Delay-aware geometric curvature feedforward (candidate, not default).**
   `k_command = k_pursuit(actual pose) - k_pursuit(on-path pose) + k_path(s + v*tau)`;
   `delta_command = atan(wheelbase*k_command)` with unchanged angle/rate limits.
   `tau = actuator_delay + steering_time_constant = 0.17 s` in the current profile.
   This preserves pursuit feedback but replaces its chord-curvature bias with the
   curvature the actuator will need. It does not change the saved line. Nominal
   curvature feedforward without delay preview worsened tracking and is not deployed.
   Shorter lookahead also became unstable at high speed; it is not selected.

The saved-line delayed-plant comparison (no Unity, no sensor noise or tire slip)
reduces first-turn outward maximum at 4 m/s from 0.0649 to ~0.04 m, and at 6 m/s
from 0.217 to ~0.10 m. A separate ellipse regression reduces outward error from
0.1258 to 0.0649 m. These are numerical acceptance evidence, not 5 s lap proof.
Replay tools: `scripts/benchmark_geometric.py`; results alongside the earlier pace
recordings in `curvature_preview_sweep.json` and `curvature_feedforward_benchmark.json`.

Live candidate session: `diagnostics/pace_turn_recovery_20261025T234837Z`.
The first two observer starts failed safely during ROS process/discovery handoff and
never armed. `drive_canary_v3` is the live reset-start check; `controller.yaml` selects
the optional feedforward and retains all earlier limits. The evaluator now also waits
for local-odometry health and controller status before arming. Do not run numerical
benchmarks or builds while driving.

### Critical time-base correction — verified Unity speed check

A failed recovery trial (`pace_turn_recovery_20261025T234837Z/drive_recovery`) had one
collision at a nominal 2 m/s. It is rejected. Audit found that Unity time advanced at
median 0.2896 simulation seconds per wall second in that trial, while the bridge used
host timestamps. Speedometer / encoder-wall-speed ratio had median 1.523 (p90 3.411).
Thus prior speeds/accelerations labeled m/s were host-time derivatives, not reliably
physical simulator rates. Prior Unity-reported lap times remain recorded facts, but
**earlier 4 m/s stage completion is not proof of a physical 4 m/s racing profile**.
This explains a major source of slow/abrupt speed feedback and inconsistent IMU/scan
motion. Geometry from scan displacement and metric encoder scale is time-invariant;
old actuator-delay and dynamic estimates require revalidation in physical seconds.

Opt-in `use_simulator_clock:=true` now unwraps Unity lap elapsed time and completed
lap durations into `/clock`; clock resets create a new monotonic epoch. All stamped
sensors in one packet share that exact clock value. Repeated-time packets do not
claim new measurements. Invalid clock packets are discarded while the existing
wall-time command/sensor leases remain enforced. No host elapsed-time fallback is
inserted into physics stamps. The bridge itself remains on wall time for command
expiry; the rest of the launch sets `use_sim_time=true` together.

The controller advances model/PI time in simulation seconds. A steady-time heartbeat
refreshes only an already validated command, with a <=0.15 simulation-second command
lease and fresh scan/steering receipt checks. It never advances the vehicle model or
arms the car. Diagnostic/supervision timers remain on steady time. Map pose fitting
now depends only on timestamp-paired raw scan pose and the static LiDAR mount; it
publishes the accepted `/pose` immediately and independently waits for the EKF when
forming map->odom. This avoids dragging a fast localization measurement behind a
slower physics-clock EKF publication. Physical filter timing matches the [Humble
robot_localization timer implementation](https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/humble-devel/src/ros_filter.cpp).

The original normal innovation gate remains. Confirmed larger corrections now require
residual <=80% of the matcher's existing residual bound (0.04 m for the current map),
three distinct consistent scans, and the earlier bounded correction/search limits.
Recovery can propagate a trusted map pose for <=0.9 **simulation** seconds with fresh
wheel/filtered motion. Uncertainty grows as `0.015 + 0.06*(age-0.3) + 0.02*v*age` m
once age exceeds 0.3 s, and must fit inside current footprint clearance above the
unchanged hard margin. This is an engineering prediction bound, not a guaranteed
collision probability. Startup always requires fresh localization; pace cannot rise
in recovery. The obstacle check can pair a fresh scan with the timestamped predicted
pose during a missing map fit, rather than stopping merely because a fit was rejected.

**Automated:** 182 functional tests passed, including real ROS slow-/clock vs
steady-timer coverage, shared packet stamps, rollover/reset, heartbeat expiry and
recovery motion checks. Targeted checks/build passed. A bridge main-scope startup
bug was caught on first connection before motion and fixed; F823/F841 checks now
cover that class of error. A stale heartbeat fault after re-arm was reproduced and
fixed with a focused regression (12 relevant tests passed after that change).

**Live speed proof:** `pace_sim_time_20261026T001923Z/drive_clock_check` used the actual
Unity simulator, no replica. Target 1.5 m/s, zero collisions, no unplanned mid-run stop,
peak derived speed 1.648 m/s. Speedometer/encoder-speed ratio p10/p50/p90 was
0.9866 / 1.0106 / 1.0251 across 160 moving samples. Speedometer is evaluation-only,
never a control input. This validates consistent physical speed units at this pace.
No completed racing lap is claimed from that short check.

Current live gate: `drive_physics_v2` / `ladder_physics_v2`, fresh physical-speed ladder
on the unchanged line. Controller PID 7463 uses explicit use_sim_time=true in its
runtime YAML; fixed bridge PID 7189 remains connected. These are session evidence,
not restart commands. Continue recorded lap/smoothness/first-turn checks toward the
unchanged **5 s** goal. No 5 s result or identified friction limit is claimed yet.

### Physical-speed ladder and measured servo update

`drive_physics_v2` completed ten crossings with rolling laps improving through
16.8824, 14.1531/13.4158, 11.1269/11.0648, 9.5822/9.5252, and
8.4018/**8.2857 s** as stages reached 4.0 m/s. There were no unplanned localization
stops in those clean laps. At 4.5 m/s the first-turn tracking/clearance gate tripped
and collision count increased by one shortly afterward. Retain the clean-lap evidence,
not a claim that the entire recording or 4.5 m/s is validated. Stopping currently
centers steering, which is a remaining risk when coasting through a bend.

Sensor-only, chronological held-out identification from this bag:

- `identify_servo.py`: effective delay **0.065 s**, time constant **0.03 s**, gain
  multiplier **1.05717** relative to the 0.48 command conversion. Held-out steering
  RMS **0.01065 -> 0.00498 rad**, accepted. Runtime `controller_identified.yaml`
  derives its values directly from `servo_audit.json` and retains use_sim_time=true.
- `identify_understeer.py`: fitted K~0.000096 s²/m in
  `r = v*tan(delta)/(wheelbase + K*v²)` improved held-out RMS only ~7%; rejected.
  No understeer gain was installed and no peak friction value is identified.
- `audit_lidar_timing.py`: scan-map yaw/gyro lag optimum was zero; rejected a
  timestamp-offset change. It does not rule out isolated asynchronous measurement
  artifacts, but does not support globally shifting every LiDAR scan.
- Delayed-plant saved-path check using the measured 0.065 s input delay reduced
  4.5 m/s RMS from 0.0743 to 0.0130 m and outward maximum 0.1017 to 0.0130 m when
  changing preview from 0.17 to 0.095 s. This is only numerical evidence; real
  high-speed acceptance remains necessary.

The first identified-servo live run (`drive_identified`) stopped at 2.5 m/s without
collision on lost scan-map tracking. Replay reproduced two consecutive raw scan
rejections at simulation stamps 1579.2436 and 1579.3437. Their motion guesses implied
~7.56 m/s despite ~2.5 m/s travel. The scan pairs themselves fit from sensible seeds.
There were no /clock jumps >0.25 s in this recording; do not blame a lap seam without
that evidence.

The frontend now obtains its nominal prior from 0.15 s of net scan displacement,
`Log(T(start-0.15)^-1*T(start))/0.15`, rather than one instantaneous increment. A
wheel-span rate that strongly disagrees with that average is ignored as an ICP seed.
This does not reject the entire sensor stream. If the first bounded local fit fails,
it retries from translation zero and an available bounded gyro rotation. All point
count, observability, overlap, residual and speed gates remain. It never labels a
prediction as a measured scan. Rejection details persist in diagnostics.

Replay of the actual bag's arrival ordering changed **1055 accepted / 2 rejected**
to **1057 accepted / 0 rejected**, with 1058 packets including the initial baseline.
A new synthetic regression covers a spiking frame/wheel rate against consistent
recent displacement. **183 functional tests passed**, targeted style and package
build passed. Arrival-order replay is an approximation to the live executor; the
live gate is still required. Current trial: `drive_robust` / `ladder_robust`.

The current prior speed profile has a theoretical floor of **5.332 s** on this path
with its existing 20 m/s² lateral, 0.6 m/s² acceleration and 0.25 m/s² coasting limits,
even if pace is set above 7 m/s. Therefore 5 s cannot be claimed by simply raising the
pace parameter. After stable 6-7 s laps, identify physical acceleration/braking and
refine the velocity profile (and the path if demonstrated necessary). A clean 1.5 m/s
stop already shows much more deceleration than the old 0.25 prior, but it has not yet
been validated across the required speed range.
## 2026-10-26: steering authority, rejected feedback, and acquisition timestamps

**Problem:** increasing physical speed to 4.5 m/s produces outward turn error and
wall contact. The earlier 4.0 m/s configuration completed rolling laps in 8.2857 s.
The 3.0–4.5 m/s audit found no steering angle or rate cap hits in that configuration;
this proves unused command range, not that every larger steering command will help.
The path and body clearance have not been enlarged or regenerated.

**Rejected live candidates:**

- `drive_turn_profile`: 8 m/s² lateral envelope, 2 m/s² planned deceleration and
  0.25 s speed preview. The user observed excessive braking. Its configuration is
  archived as `rejected_turn_profile.yaml`; it is not the active solution.
- `drive_yaw_feedback`: instantaneous yaw-rate feedback gain 0.7 with the old
  lookahead. It collided near the final bend at approximately 4 m/s.
- `drive_yaw_short`: the same feedback with shorter speed lookahead (0.2 s instead
  of 0.35 s) and a three-sample steering-speed median. The user observed oscillation;
  telemetry shows alternating turn corrections and eventual angle/rate saturation,
  followed by contact. This candidate is rejected. Do not increase its feedback gain.
  Config archived as `rejected_yaw_feedback.yaml`.

These recordings are under `diagnostics/pace_sim_time_20261026T001923Z/`.
The strong yaw correction was

    delta_cmd = delta_geometry + 0.7 * (delta_geometry - atan(L * r_IMU / v)).

It confounds an actuator/tire response that has not yet settled with steady
understeer. Repeatedly reversing the added correction while the previous command
is still taking effect can create an oscillation. A delayed kinematic numerical
check passed, but that was insufficient to validate the Unity vehicle. The current
measurement profile sets this feedback gain to **zero**, restores lookahead 0.35 s,
and removes the rejected corner-speed/preview changes.

**Concrete timing issue:** the original steering feedback uses `Float32`, without a
header. The tracker stamped it with its current ROS clock on callback. In the new
recording, IMU receipt time minus physical header time ranges down to -0.0836 s.
A packet can arrive before its corresponding `/clock` update is processed. Therefore
receipt-clock stamping cannot establish exact steering acquisition time, and the
previous 0.065 s delay fit needs rechecking with stamped feedback.

The bridge now additionally publishes `/autodrive/roboracer_1/steering_state`
(`sensor_msgs/JointState`, name `steering`, raw feedback angle in `position[0]`),
using the same acquisition header as the IMU, LiDAR and encoders. Legacy feedback
remains available. After seeing valid stamped feedback, the tracker uses it
exclusively. An early packet is queued until its physical clock time is reached;
it is never relabelled with the preceding frame's time. The recorded calibration
script uses this header and will not accept a new fit from legacy receipt-only
feedback. New recordings explicitly include the stamped topic.

A timestamp error Delta_t creates a heading-prediction error approximately
`Delta_psi = r * Delta_t`, and a distance error approximately `v * Delta_t`.
At 4.5 m/s, 0.08 s corresponds to 0.36 m of travel, enough to materially change
turn-preview timing. This is an error scale, not a claim that every sample has
that offset or that this alone explains the collision.

The tracker also supports short gyro-based propagation between accepted map poses,
with causal timestamps and a kinematic fallback for missing gyro data. This does
not measure lateral sideslip or identify tire friction. A three-sample median is
used only for steering lookahead/feedback speed, so an isolated 4.0 → 2.7 → 4.0 m/s
sample cannot reverse that correction. Actual speed remains visible to longitudinal
control and supervision.

**Acceptance before raising pace:** record a stable run with additional yaw feedback
disabled, verify steering headers match sensor acquisition time, fit delay/response
on one portion and score a held-out portion, then test the corrected preview on the
same path. Check actual-vs-planned turn error, oscillation, actuator saturation,
collisions and rolling simulator lap time. A completed numerical fit alone does not
validate a faster lap. Five-second laps remain unachieved.

### Stamped-feedback measurement result

`pace_steering_timestamp_20261026T121507Z/drive_stamped_baseline` completed eight
crossings with **zero collisions** at a 3.5 m/s pace, best rolling lap **9.6002 s**.
No faults were latched; this is a measurement run, not the pace goal. The record
contains one slower 13.6129 s lap and isolated waiting statuses, so it does not prove
all intermittent slowing is solved.

The header-based servo fit found delay **0.075 s**, time constant **0.03 s**. Held-out
angle RMS was 0.00201 rad versus 0.00222 rad for the deployed 0.065/0.03 candidate.
That small improvement fails the required 20% gate, so the configured delay was
**not changed**. The timing ambiguity was real, but this result does not support
blaming a large hidden steering delay for the overshoot.

`identify_turn_response.py` additionally tested a first-order response from actual
wheel angle to IMU yaw rate, `tau * dr/dt + r = gain * v * tan(delta) / L`.
The best fit had zero extra delay, minimum tested tau 0.005 s and gain 0.980; held-out
RMS was 0.01744 rad/s. Adding body-response delay did not improve the fit and was
**rejected**. These results cover measured speeds up to 3.62 m/s; high-speed grip
and response remain unproven. No friction value was learned or applied.

Current follow-up: yaw feedback remains disabled, the old corner-speed envelope is
restored, and speed lookahead is tested at 0.25 s (1.6 m at 4 m/s, versus 2.0 m at
0.35 s). Pure pursuit lateral-error gain scales approximately as `2 / lookahead²`,
so this increases correction for an existing path error without increasing the
hard steering cap. It can amplify noise or delay-induced oscillation, so clean
Unity evidence is required before keeping it or increasing pace.

Automated evidence before these parameter trials: **194 functional tests passed**,
targeted lint passed, package build passed. Timestamp regression verifies that a
packet arriving before `/clock` keeps its acquisition time and that legacy feedback
cannot overwrite stamped measurements. The temporary yaw feedback passed numerical
checks but failed live; numerical passes are explicitly not simulator validation.

### 2026-10-26: feedforward multiplier and confirmed duplicate-time stop bug

At the user's request, `geometric_feedforward_multiplier` scales only path
curvature feedforward. The current experiment is **1.05**, with yaw feedback off,
lookahead 0.25 s, the previous speed envelope, unchanged path and body margins:

    kappa_cmd = kappa_PP(actual) - kappa_PP(on_path)
                + multiplier * kappa_path(s + v * preview_time)
    delta_cmd = atan(wheelbase * kappa_cmd)

Feedback is not amplified, so a straight has the same error correction as before.
The existing steering angle/rate limits still apply. Stopping uses the same
multiplier/lookahead to avoid switching steering geometry during coast-down.
Regressions verify unchanged straight-line feedback and isolated curvature scaling.
Every controller replacement now archives the exact YAML it started with.

The user observed repeated stops in `drive_ff105_v2`. This recording establishes a
specific non-steering fault. Two timer calls occurred at each of two identical
physical timestamps:

| Physical stamp | First throttle | Duplicate throttle | Outer speed request |
|---|---:|---:|---:|
| 1249.8500 s | 0.0280757 | 0.0 | 0.54 → 0.57 m/s |
| 1256.9500 s | 0.161114 | 0.0 | 3.78 → 3.81 m/s |

The ROS physics timer was called twice without time advancing. `SpeedController`
correctly rejects `dt=0` by resetting, but the tracker should never have passed it
that duplicate call. Resetting its internal reference to zero made subsequent calls
keep coasting until the car stopped, while the outer reference continued toward
4.5 m/s. This explains the otherwise contradictory `reason=tracking`, high outer
speed request, and prolonged zero throttle. The bridge gate remained fresh/exclusive
throughout; those cuts were not watchdog expiry or localization rejection.

The fix returns before polling/submitting the tracker or changing speed/steering
state when simulation time has not advanced. The existing independent heartbeat
continues its bounded command lease and sensor-freshness checks. A reversed clock
still latches a reset stop. New status fields expose actual control dt, cumulative
skipped duplicate ticks, and the **internal** PI reference separately from the
outer speed command. A regression starts with a moving car and nonzero throttle,
runs three duplicate callbacks, and verifies its reference, integral, steering and
command are preserved. A second regression verifies a reversed clock still stops.

The evaluation-only velocity audit gives simulator-speed/encoder-speed p10/p50/p90
**0.993 / 1.020 / 1.031** over 202 moving samples. This does not support changing
encoder conversion to explain these stops; the recorded control-time bug is direct
evidence. No new conversion or friction estimate was installed.

`drive_ff105` did not arm because discovery had not yet delivered odometry to the
replacement controller. `validate_mapping.py` now waits for the controller's own
odometry message count, as well as the existing stationary readiness checks. That
startup failure produced no autonomous motion and is not a failed turning trial.

### Duplicate-time guard live check and startup readiness

The first `drive_tick_guard` attempt never armed: its replacement controller had not
yet received valid local-odometry health, despite the observer seeing that topic.
The observer now additionally waits for the controller's own `input_ready` status;
this uses the same input-health predicate as arming, not another inferred timeout.

`drive_tick_guard_v2` used the same 1.05 feedforward and 4.5 m/s target. All 195 enabled
observer samples reported tracking, and **none requested zero throttle while moving
above 1 m/s** before the final stop. It still collided near the last bend, so this
is not a successful high-speed lap. No duplicate tick occurred in this short live
run; the guard itself is verified by the recorded pre-fix reproduction and regression,
not by claiming this particular run exercised it. The first startup-correction
commands hit the angle/rate limits while essentially stationary; the last-bend
failure occurred with angle requests around 0.18–0.22 rad, below the 0.35 rad cap.

The next comparison uses multiplier **1.1**, yaw feedback zero, the same 0.25 s speed
lookahead, and the previous speed envelope. Current recording: `drive_ff110`.
Do not claim the multiplier fixes turning until that live result is reviewed.

### Quick slip verification against the actual Windows Unity build

The 1.1 run (`drive_ff110`) still collided; its extra steering did not solve the
last-bend failure. `audit_turn_failure.py` compares acquisition-stamped feedback,
IMU yaw, independent Unity heading changes, speed and controller commands.

- Before the stop, independent heading-rate/IMU disagreement was only **0.00861
  rad/s RMS**. The loss of rotation is physical motion, not just a map-yaw artifact.
- Throttle stayed positive before the clearance stop; there were **no moving
  zero-throttle samples**. The earlier duplicate-time stop bug is separate.
- At roughly 4.4–4.5 m/s, feedback angle grew from **9.0° to 13.3°**, while
  measured yaw rate fell from approximately **2.06 to 1.14 rad/s** before the stop.
  The yaw-based achieved lateral-acceleration proxy fell from 9.1 to 5.1 m/s²;
  no-slip demand grew from 9.3 to 14.4 m/s². This proxy is not a direct tire-force
  measurement or a calibrated friction coefficient.
- Ground-truth velocity direction stayed within about 0.6° of the vehicle's heading
  in that window. Roll/pitch maxima were 5.27°/1.77°; the yaw-rate loss is not
  explained by a large rollover/projection effect.

The running executable was located at
`C:\Users\alexr\Downloads\autodrive_simulator_practice_windows\autodrive_simulator\AutoDRIVE Simulator.exe`.
Read-only UnityPy inspection of that exact build's `Data/level0` found the four active
front/rear WheelColliders, all with sideways friction:

| Serialized setting | Value |
|---|---:|
| Extremum slip | 0.01 |
| Extremum value | 1.0 |
| Asymptote slip | 0.10 |
| Asymptote value | 0.5 |
| Stiffness | 1.0 |

The WheelCollider curve's reduction in force after peak slip is documented in the
[Unity manual](https://docs.unity3d.com/Manual/wheel-colliders-friction.html).
Together these are **strong evidence for nonlinear understeer/front-tire slip**.
They do not directly observe `WheelHit.sidewaysSlip`, actual individual-wheel steer
angles, or runtime script overrides of serialized settings. Do not describe this as
conclusive per-wheel telemetry, or assume that 1.0 is a fully identified effective
vehicle friction coefficient. Comparing steering magnitudes without speed is
misleading: no-slip demand scales as `v² * tan(delta) / wheelbase`; the largest
commands in the guarded run were near-stationary startup corrections.

Evidence: `drive_ff110/turn_failure_audit.png`, `turn_failure_audit.json`,
`actual_vs_planned.png`, and session-level `unity_vehicle_assets.json`. The latter
records the actual asset path and SHA-256, wheel names and serialized values.

Current handoff: the car is disabled with throttle/steering zero. The retained
source profile is restored to **4 m/s, multiplier 1.0, lookahead 0.25 s** (six clean
crossings, best 8.5238 s in `drive_tighter`). The stopped runtime is still the failed
1.1 profile, archived in `controller_ff110/controller_config.yaml`; replace it
before rearming. Do not increase feedforward blindly. Next work is an identified
nonlinear steering/grip envelope and continuous speed control on the unchanged
corridor, followed by recorded pace increases. **Five-second laps are not achieved.**

### Future: deliberately account for slip (user request)

The user explicitly wants future racing to exploit useful, bounded slip when it
reduces lap time. Keep this for the vehicle-identification/dynamic-NMPC stage; do
not add it to the current geometry-only optimization by increasing a multiplier.
Estimate body sideslip and yaw, identify front/rear tire force versus slip and
combined longitudinal/lateral demand, validate on held-out laps, and optimize
within the identified region with a recovery strategy. Distinguish controlled
slip near useful tire force from the observed post-peak front understeer. Preserve
the corridor/path/trajectory interface so a nonlinear dynamic optimizer can replace
the current time-envelope objective later. Current priority remains the generalized
racing line, with the successful speed controller and limits unchanged.

## PAUSED CHECKPOINT — 2026-10-26 (explicit user request)

The user is disconnecting from the internet and will explicitly request continuation.
Stop autonomous goal work until then. The five-second objective remains incomplete.

**Working live baseline:** `drive_grip_v1` completed **17 crossings, zero collisions**,
best rolling simulator lap **7.3007002 s**. The user said it looked really good.
Continuous PI speed control and the fixed-path grip envelope are working; do not
retune these while comparing new lines. The active vehicle controller is disabled,
not stopping, and publishing throttle/steering zero. No validation/optimizer/test
process remains active. The ROS bridge/localization stack remains connected.

- Container: `roboracer-feature1-live`.
- `/tmp/pace_run_dir`:
  `/home/autodrive_devkit/src/autodrive_devkit/diagnostics/pace_steering_timestamp_20261026T121507Z`.
- Last driving controller PID: **12856** (`controller_grip_v1`); revalidate before use.
- Working configuration: `config/racing_grip_profile.yaml`; exact runtime copy:
  `controller_grip_v1/controller_config.yaml`.
- Shared speed limits: maximum 5.5 m/s, lateral budget 8.5 m/s², nominal friction 1.0,
  grip fraction 0.95, acceleration/braking 1.5 m/s², preview 0.35 s. Continuous PI
  enabled, throttle rise 0.1/s, fall 0.12/s. These are fixed for the path comparison.
- Working path remains `diagnostics/planning_features_6_7/validated/path.npz`.
  Its SHA-256 remains D47B2393CFE6FDE1418AA3CDE14C1534E2EFB926519CDD8DC27E82754978ECC8.

**User steering:** prioritize a generalized time-optimal/possibly late-apex line now;
keep the successful speed controller/profile limits unless changing them is necessary.
No corner IDs, fixed apex coordinates or track-specific phase windows in planning.
Future controlled-slip identification and dynamic NMPC are explicitly requested as a
later direction; that note is above. The physical-time speed-ramp improvement discussed
in commentary was NOT implemented, to preserve the successful controller during comparison.

**Implemented offline planner:**

- `autodrive_roboracer/lap_time_planning.py` handles generic map/corridor/config I/O,
  provenance, NPZ/CSV artifacts and comparison images.
- `autodrive_roboracer/lap_time_sqp.py` jointly linearizes full nodal lateral offsets
  and relative squared-speed variables. Periodic acceleration/braking and combined
  grip constraints couple corner geometry to the following straight. Every retained
  step improves the independently recomputed real envelope time and passes dense
  footprint, seam, self-intersection, steering-angle and steering-rate checks.
- The first coarse SLSQP prototype (`planning_lap_time_v1`) found no validated improvement
  and was replaced. The lifted-QP candidate (`planning_lap_time_v2`) improves model time
  **6.9645891 → 6.6244185 s**, path length **32.68650 → 31.16804 m** (~4.88% model time).
  Its minimum body clearance is **0.205631 m** versus unchanged required **0.195031 m**;
  peak curvature **0.659073/m**; planned steering-rate peak **0.999489 rad/s**.
  This is OFFLINE evidence only. It has NOT been driven or promoted over the baseline.
- Comparison images: `planning_lap_time_v2/path_comparison.png`, `candidate_speed.png`.
- Source controller-config SHA-256:
  `87542bdf788a4ee76666d855e8e17d7817cd0bf2886007a957b213f18ec85fe2`.
- QPs often reach their iteration cap; that status is retained in the report. They
  supply only search directions. Dense nonlinear validation and true model-time descent,
  rather than a solver success flag, determine acceptance. This is local optimization,
  not a global optimum or a verified simulator-time improvement.

**Exact next step:** review steering-rate headroom before testing v2. Its modelled
peak nearly uses the configured 1 rad/s servo slew limit, while the current driver
limits each steering change using nominal 0.05 s even when actual physical callbacks
are slower. Do NOT blindly drive a candidate that relies on all that authority.
A possible generic planning-only policy is a rate budget of
`min(hardware_rate, max(baseline_planned_peak, 0.5 * hardware_rate))`, preserving at
least the baseline's feasible activity while reserving tracking authority. This policy
was considered but NOT implemented. Alternatively correct actual-time steering slew,
but avoid changing the successful controller without necessity. Decide from evidence,
regenerate to a NEW output directory if needed, visually inspect, then perform a bounded
recorded comparison using the exact same speed-control YAML and map.

**Checks:** latest full functional suite **207 passed**, targeted changed-file lint passed.
Synthetic planner tests cover a circle, a different ellipse, rotated/translated map frame,
both directions, periodic seam and rejection of incompatible tracking limits. One
package-style warning remains historical. Package build was last run for the continuous
speed-controller feature; BUILD AGAIN before using the new planner console entry point
or updated observer via installed package. Offline `python3 -m ...` ran from source.

**Test harness fix:** `scripts/validate_mapping.py` now counts NMPC travel using its own
unwrapped route progress and a fraction of that route length, rather than the independently
resetting mapping-session distance. This avoids the earlier requested-four-crossing test
running for seventeen crossings. It has two synthetic regressions, included in 207 checks;
its shortened live stopping gate remains to be verified in the next trial.

The unchanged 5.5 m/s cap itself gives the 31.168 m candidate an absolute time lower
bound of 5.667 s even without corner slowing. Therefore the full ~5 s objective cannot
be claimed from this geometry change with all current velocity limits fixed; any later
necessary cap adjustment must follow the user's requested path comparison first.

## Resumed 2026-10-26: steering headroom and controlled path comparison

The user resumed after the explicit pause. The shared 5-second objective remains
incomplete. Working baseline remains the 17-crossing, collision-free `drive_grip_v1`
(best 7.3007002 s). Vehicle speed-profile numbers and clearance are unchanged.

The timing planner now reserves steering slew authority generically. Its budget is
`min(hardware_rate, max(baseline_planned_peak, fraction * hardware_rate))`.
No corner ID, apex coordinate, or track phase is used. Defaults reserve 50%; the
selected stronger candidate uses fraction 0.75. The source vehicle's configured
physical limit stays 1 rad/s. Baseline feasibility is retained even on a different
track whose valid source line already needs more than the fractional budget.

- `planning_lap_time_v3_rate_reserve`: model 6.89570 s, planned rate 0.49691 rad/s.
- `planning_lap_time_v4_restored`: same retained result. Private seed restoration can
  reduce a slew-constraint violation before time descent, but no infeasible seed can
  be exported. Out-of-corridor proposals are rejected before expensive validation.
- `planning_lap_time_v5_rate075`: selected offline candidate, model **6.6289646 s**
  versus 6.9645891 s source; minimum body clearance **0.207100 m** versus unchanged
  0.195031 m requirement; peak curvature 0.657306/m and planned slew 0.749651 rad/s.
  The source controller-config SHA-256 remains
  87542bdf788a4ee76666d855e8e17d7817cd0bf2886007a957b213f18ec85fe2.
  It remains unvalidated in simulation until the live comparison passes.

A necessary steering-timing correction was implemented without changing speed
settings: PP steering slew now uses actual elapsed simulation time rather than an
assumed 0.05 s interval. Thus `abs(delta_new-delta_old) <= rate_limit * elapsed`.
The old code unintentionally reduced physical steering authority when callbacks
were slower than 20 Hz. The explicit stopping follower uses the same timing rule.
The speed-command ramp remains unchanged; regression tests assert identical speed
commands while varying steering intervals. No path is recalculated while driving.

The first cold baseline (`drive_timed_baseline`) collided before a new rolling lap.
This was NOT a test of the new line. Recorded evidence revealed another state-input
bug: fresh wheel speed was being overridden solely because a scan-motion estimate
was lower. Examples show scan speed ~2.7–3.2 m/s while independent Unity speed was
~4.9 m/s; throttle then rose rather than slowing for the bend. The bridge gate stayed
fresh and the unchanged speed envelope requested corner slowing. Wheel velocity
was much closer to independent speed (median true/wheel ratio 0.9638).

The selector now keeps fresh calibrated wheels as primary. Scan-ground fallback is
used for stale/missing wheels, explicit stopping, or the asymmetric wheel-lock case
(near-zero wheels with positive ground motion). It does not interpret a low scan
estimate alone as proven wheel spin. A regression verifies repeated low scan speed
cannot override fresh moving wheels and that stopping still selects ground motion.
This changes source reliability, not the velocity-profile parameters.

Latest completed broad checks before the selector fix: 210 functional tests passed;
its targeted checks passed (26 tests). The next full run/build is in progress.
Next live action: repeat the baseline after the user's reset, then compare candidate
v5 using the exact same code and speed-control YAML. Do not attribute a baseline
failure to a different racing line or silently raise grip/clearance to hide it.

## Stable racing calibration and generated-data ignore rules (2026-10-26)

Root and Devkit ignore rules exclude diagnostics, ROS bags, Python bytecode/caches,
virtual environments and build/install/log output. Source code and configuration
remain visible. `git check-ignore` verified representative recordings/cache/build
paths. No recordings were deleted, no index was rewritten and no commit was made.
Ignore rules do not remove blobs already present in repository history.

The wheel-primary fix passed the broad suite (211 tests), then produced five clean
baseline crossings (`drive_wheel_primary_baseline`, best 7.6086001 s). The following
candidate trial (`drive_time_line_v5`) completed six crossings without collision,
but stopped on tracking/body-clearance limits. Best lap 7.8365998 s. This was not a
fair comparison: the encoder conversion rose 0.05956898 -> 0.06661196 during the
candidate, with independent true/wheel speed ratio median 0.88472. Both the speed
controller and pose propagation consumed that changing scale.

For a constant metric conversion c and mean raw encoder rate q, v = c*q. A 12%
increase in c makes the same physical wheel motion appear 12% faster. Controlling
that estimate to a fixed target slows the physical car; integrating it also biases
pose between map corrections. Traction and scan-matching errors cannot be identified
as wheel geometry from these racing data alone. Therefore the launch freezes the
validated LiDAR-only c = 0.060904365472696495 during racing (`controller:=nmpc`),
while mapping retains guarded refinement. This does not disable future parameter
learning: learn slip/friction/dynamics separately, with identifiable data and held-out
evidence, rather than changing the metric conversion mid-comparison.

Implementation: `refine_encoder_scale` defaults true in the standalone frontend;
racing launch sets false. False requires a restored or explicit scale. Status exposes
`encoder_refinement_enabled`. A regression feeds 300 biased/slipping observations
and verifies the restored conversion remains constant. **212 functional tests passed**,
changed-file lint passed, and ROS package build passed. Live restarted frontend
reported refinement=false, no calibration samples, zero stationary speed, valid
scan-to-map matching with approximately 6 mm residual, and reset_pending=false.

`drive_frozen_baseline` completed five crossings, zero collisions, no controller
faults, best 7.7645998 s; conversion stayed fixed. The new line is now being tested
as `drive_frozen_candidate` with the exact same archived speed YAML. No speed,
clearance or steering-gain retune accompanied this comparison. Wait for the complete
candidate evidence before selecting a production line.

## Paused checkpoint for track swap (2026-10-26)

The user asked to stop if ~7.4 s is the best with current changes. No further tuning
or driving is authorized by that message. The ~5 s goal remains incomplete/paused.

Fair fixed-calibration comparison used the identical grip-profile YAML, unchanged
speed envelope, same controller code, map, clearance, conversion and steering gains:

| Recording | Crossings | Collisions / controller faults | Best rolling lap | Rolling median |
|---|---:|---:|---:|---:|
| drive_frozen_baseline | 5 | 0 / 0 | 7.764600 s | 7.788100 s |
| drive_frozen_candidate | 8 | 0 / 0 | 7.426600 s | 7.443600 s |

Exclude each run's first crossing from rolling statistics because the Unity lap
clock includes stationary time between tests. The candidate improves the median by
4.42%; seven complete rolling lap times are 7.4516, 7.4766, 7.4396, 7.4776, 7.4436,
7.4266 and 7.4436 s. Sensor-localized path RMS error is 0.03223 m; independent Unity
travel RMS error is 0.05816 m after one initial-pose alignment, p95 0.13513 m. Unity
pose remains evaluation-only. No controller faults occurred before planned disarm.

Artifacts under diagnostics/pace_steering_timestamp_20261026T121507Z:
- frozen_comparison_report.json
- drive_frozen_candidate/actual_vs_planned.png and tracking_report.json
- planning_lap_time_v5_rate075/path.npz and report.json
- controller_frozen_candidate/controller_config.yaml (exact unchanged profile)
- frozen_frontend/ (fixed conversion and reset evidence)

Final runtime controller PID 15156 remains disabled; the bridge is left connected.
Frontend PID 14858 uses fixed conversion 0.060904365472696495. Check processes rather
than assuming these PIDs survive a restart. The shutdown disarm succeeded.

**Next step, only when requested:** switch the Unity track, acquire a fresh slow map,
validate map closure/relocalization, regenerate its corridor and racing line, and then
start low-speed tracking validation. Do not drive the new track with this saved map,
old path or old localization origin. Planner and controller algorithms are generalized;
map, corridor and path artifacts necessarily describe the individual track. Tire/grip
limits also require validation on a different track/surface; controlled-slip learning
remains future work, separate from frozen wheel geometry calibration.

## Sharp mapping hairpins (150-degree turn), 2026-10-26

The patched SLAM overlay passed native 122/122 wall regression AND the live
stationary gate. In combined_edge_20261026T212026Z, mapping began without relaxed
bootstrap, agreement reached 1.0, and remained ~0.956 at the first sharp corner.
The controller then stopped after ~19.8 m on `no clear path`, independently of SLAM.
No collision was reported. User identified this corner as approximately 150 degrees.

Mapping now retains normal gap following on straights and adds `mapping_gap.py`:
use the full 270-degree view to identify sharp openings; evaluate 13 steering
candidates over at most 2 m, at 0.05 m spacing. For each candidate, use bicycle
curvature kappa = tan(delta)/L and pose x=sin(kappa*s)/kappa,
y=(1-cos(kappa*s))/kappa, yaw=kappa*s. Check a swept rectangle (front 0.40 m,
rear 0.12 m, half-width 0.14 m) against measured hits in the LiDAR frame, including
the 0.2733 m mounting offset. Leading-footprint probes must remain visible and
not pass through blocked/invalid rays. +inf stays visible open space. Candidate
score favors free travel, opening alignment and continuity; no track coordinates
or corner IDs enter it. Preserve stop when no footprint-safe arc has >0.55 m room.
Rear blind space remains a limitation; this low-speed local preview does not certify
unobserved moving obstacles or turn-in-place feasibility.

The steering limit is unchanged at 0.52 rad: R_min = 0.33/tan(0.52) ~0.576 m.
A 150-degree route direction change is accumulated yaw, not a 150-degree steering
command. Even at maximum steering it needs ~1.51 m of arc travel plus footprint
room, so turning must begin early. Measured-speed PI now receives clearance ALONG
the checked curve when turning, rather than a straight ray into the outside wall.
Its existing lateral limit naturally gives sqrt(0.5/R_inverse) ~0.54 m/s at full
steering. There is no throttle-floor override or permission to drive through a wall.

Tests cover mirrored 120/150-degree synthetic corridors, open straights, solid
obstacles and NaN input. The recorded stopped hairpin correctly remains infeasible
rather than falsely promising recovery. Numerical preview on its pooled scan took
~16 ms in the isolated stopped check; it is only used for mapping, not racing MPC.
The original gap module and its 20 retained baseline tests are unchanged. First 27
mapping/gap transport tests passed; full suite/build in progress (session 94199).
User reset Unity to start and selected Autonomous for the next combined trial.

### Latest automatic transition evidence (combined_loopguard_20261026T220813Z)

The revised raw-odometry return detector succeeded: mapping -> coasting at
43.9447168 m -> saved graph + direct occupancy -> planning, with no reset or user
command between stages. Saved prefix:
mapping/track_1793052549907286265. Planning initial stopped map pose:
[-0.5345700784, -0.2036720148, -0.3429725778], clockwise=false.
Planner then stopped safely with `smoothed reference left free space`. Thus automatic
mapping/save handoff is verified, but racing remains unvalidated. All children exited;
no car driving or bridge is active at this checkpoint. No new physical reset has
been requested since the user reset for this run; that reply was consumed.

Strict topology guards were preserved. A proposed start-seeded component selection
was experimentally added then fully removed from production source. Old replay
maps are diagnostics only. The current saved map passed single-component/infield
topology, but the boundary-bisector reference is unsafe at sharp bends. Tests remain
234 passed before this run. Current offline investigation: use SLAM's corrected
chronological graph poses as an alternative reference seed, while preserving the
same dense full-footprint/steering gates. `replay_karto_dataset.cpp` now has `stored`
mode to export actual saved graph poses without rematching; it is a diagnostic
helper, not invoked by normal control. Native compile/seed audit exec session 66272.
Do not export or drive any invalid seed, reduce margins, or claim racing passed.
