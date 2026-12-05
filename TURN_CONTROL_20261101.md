# Smooth turn control, unchanged straight speed

Controller revision: `curve_control_20261101`, applied to the existing experimental
`track3_fullspeed_physics_20261101` candidate. Its path, velocity profile, 12 m/s
maximum-speed setting and approximately 10.01 m/s planned peak are unchanged.
The previous controller configuration is preserved in
`controller_before_turn_tuning_20261101.yaml` inside that candidate.

## Recorded evidence

`launcher_run-generated_20261101T025348_378327Z` recorded a 12.1153 s rolling lap
before colliding in the tight right bend on a subsequent circuit. The controller
remained in tracking mode and received fresh map poses and speed updates.

The near-stops exceeded what the profile requested. In the left hairpin, measured
speed reached 0.933 m/s while target speed was 2.743 m/s; the following traversal
reached 0.976 m/s against a 2.665 m/s target. Causal replay of the original PI
using the recorded reference, velocity and dt reproduces its throttle commands
exactly. It retained negative integral correction of approximately -0.73 to -0.76
into these slow turns. Its velocity-only throttle correction also drove the
vehicle into stronger lift-off braking than the spatial planner's 4.5 m/s² budget.

At the crash bend, tracking error grew through 0.2 m to over 0.7 m while reference
speed was around 2.4–3.2 m/s. Yaw response fell short of the requested turn and the
car ran wide. Map fits remained fresh with roughly 0.009–0.019 m residuals and
high overlap; these residuals are diagnostics, not absolute pose-error guarantees.
This does not establish that every planned corner speed is physically achievable.

## Changes

The selected candidate now uses an opt-in inverse-response speed controller.
The original PI remains the default for other configurations. A saturating
vehicle-response approximation was fitted to IMU acceleration and recorded
commands using the first two circuit traversals, with the subsequent traversal
held out. Best fitted command delay was about 80 ms. Rounded response parameters:

- Drive gain: 274 m/s² per normalized throttle.
- Maintenance throttle: 0.006 + 0.0388 × speed in m/s.
- Acceleration/deceleration saturation: 3.5 / 7.2 m/s².

The controller combines the unchanged profile's planned acceleration with velocity
feedback, then inverts that response. It can request partial throttle during a
planned slowdown rather than saturating lift-off braking. Maintenance throttle
and acceleration-domain integral correction reduce the deep apex undershoot.
The fitted response has about 1.82 m/s² held-out acceleration RMS error; it is an
approximation, not recovered Unity motor source or a simulator performance claim.

For lateral tracking, lookahead is shortened only in tight bends (0.8 rad arc
lookahead, with a 0.45 m minimum). Existing lookahead on straight/gentle segments
is unchanged. Yaw feedback gain is 0.3, correcting a turn-response deficit before
large position error accumulates. Physical steering angle/rate bounds are unchanged.

Existing completion-mode behavior remains enabled; predictive-stop gates were
not restored. No corner-speed floor was imposed and no straight speed was reduced.

## Validation and next run

Focused controller, trajectory, geometry, heartbeat and orchestration checks passed.
The delayed longitudinal-response tests include noisy delayed speed measurements
and perturbed drive/braking parameters: the test trajectory settles around its
2.8 m/s apex target and returns to its 9 m/s straight target without a near-stop.
These are numerical response tests, not Unity trials. The installed controller
also initialized disabled on an isolated ROS domain without publishing commands.
Replay preflight verified the route/profile hashes and the package was built.

No simulator driving was performed by the agent. Run the **same candidate** with
**Trust planned speed profile** checked. The new log should report
`speed_controller: inverse_response`. Closed-loop improvements and any new lap
time still need user-operated validation.

Reproduction scripts: `diagnostics/fit_turn_response_20261101.py`,
`diagnostics/apply_turn_tuning_20261101.py`, and
`diagnostics/check_turn_controller_20261101.py`.
