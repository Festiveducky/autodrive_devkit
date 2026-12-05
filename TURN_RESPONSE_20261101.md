# Repeated corner slowdowns and steering-rate diagnosis

Examined all three attempts: `launcher_run-generated_20261101T143502_820681Z`,
`launcher_run-generated_20261101T143539_586885Z`, and
`launcher_run-generated_20261101T143637_150818Z`. All used
`track3_exit_apex_long_20261101`. No Unity driving was performed for this work.

## What the recordings show

Enabled control remained in `tracking`; there was no supervisor stop at the
slow corners. Commands reach the configured 1 rad/s steering slew, with the
software limiter active on about 7–12% of ticks across these attempts. The
representative slow-corner samples have that limiter inactive. Holding a large
steering angle should not use a nonzero steering slew indefinitely: slew is the
rate of changing wheel angle, whereas yaw rate is how fast the body turns.

The calibrated, time-aligned steering estimate mostly follows commanded slew.
This establishes use of the software authority, not the simulator hardware's
absolute maximum. A delay/first-order fit to the third attempt gives roughly
0.10 s delay plus 0.03 s time constant, versus the old 0.065 + 0.03 s preview.
The aligned estimate includes short extrapolation, so this is approximate.
New logs now include the latest calibrated steering feedback angle/rate directly,
the commanded physical angle, and the planned steering-rate budget.

Throttle repeatedly falls to zero or almost zero while entering a turn above
the planned speed. Recovery from coast is then limited to 0.1 throttle units/s,
even though restoring speed-holding throttle initially only releases braking.
The earlier integral-memory fix did not solve this actuator-recovery problem.
For example, the third run reaches 0.735 m/s against a 2.986 m/s target at
stamp 32.686 s; throttle is only 0.063. At the second tight bend, diagnostic
ground-truth speed reaches about 0.624 m/s. Ground truth is used only for
analysis; it does not feed the controller or planner.

There is also entry overspeed and weak yaw response under high cornering demand.
More steering cannot be assumed to solve tire saturation. One crash has a
separate roughly 1.8 m controller-pose discontinuity in 59 ms at stamp 46.436 s.
That is recorded separately, not attributed to wheel steering slew or declared
fixed by this work. The three-run summary is preserved in
`diagnostics/turn_response_20261101/recorded_attempts.json`.

## New selectable candidate

Select **`track3_turn_response_20261101`** on the same saved track_3 map.

- It uses the identified-response speed controller instead of the old velocity
  PI, supplying partial throttle for planned deceleration and neutral throttle
  through the apex. Optional maintenance recovery restores holding throttle
  promptly when at/below target; acceleration above neutral retains its bound.
- Corrective deceleration is limited to the planned 4.5 m/s² rather than letting
  PI error demand full lift-off. Neutral-throttle calculation previews the
  commanded acceleration by 0.18 s to account for delayed speed/actuation;
  otherwise stale high-speed neutral throttle cancels desired braking.
- The new path budgets 0.7 rad/s steering slew. The runtime controller retains
  the full 1 rad/s for tracking corrections. Planner, generated replay, saved
  archives and runtime recompute the same reserved envelope.
- Steering feedforward preview is 0.14 s. Exit lookahead gain is reduced from
  0.5 to 0.25 to preserve more feedback authority with weak turning response.
- The lateral budget is 6.4 m/s² instead of 7, providing some reserve against
  the observed understeer. Corner-grip reserve prevents full forward acceleration
  while lateral demand uses that budget.
- Maximum speed remains 12 m/s, acceleration 3.5 m/s², throttle rise 0.1/s,
  maximum throttle 0.6, and full steering slew 1 rad/s. The physical footprint
  and existing geometric clearance margins are unchanged. No speed floor or
  new collision-stop gate was introduced.

The 600 s search generated a validated line with minimum planned speed 2.180 m/s
and peak 9.767 m/s. Its periodic-envelope estimate is 10.979 s. The earlier
10.731 s line assumed the faster steering transitions and higher cornering
budget; a lower model estimate is not proof it can run faster in Unity.

## Verification and test

New longitudinal tests cover noisy, delayed speed (40, 120 and 200 ms), throttle
rise 0.1/s, corner holding and neutral-throttle recovery. Envelope tests verify
the 0.7 rad/s planned slew while retaining a 12 m/s straight ceiling.
Controller, geometric, coherent-state, envelope, generated-replay and nonlinear
planning tests passed. The replay integration-test subprocess timeout was
increased from 4 to 15 s for cold plotting imports; its tiny search budget remains
0.001 s.

Delayed closed-loop approximations also complete two laps with 100 ms steering
delay, steering slew as low as 0.7 rad/s, reduced yaw response and a 6.4 m/s²
lateral limit. Minimum rolling speeds are about 2.26 m/s, with peak path error
0.043–0.143 m. These are model checks, not Unity results or a verified 11 s lap.
They do not cover the recorded localization discontinuity.

The package built, generated replay and GUI listing validate, and the installed
controller initialized disabled on ROS domain 87 with the intended parameters.
The frozen 13.3548 s archive still passes all checksums. Older candidates remain
selectable with their own settings.

Refresh the GUI lists, select the existing map and new candidate, enable Trust
planned speed profile, reset to the original start, and Run generated for three
laps. The path is already generated. Diagnostics and offline comparison results
are in `diagnostics/turn_response_20261101/`.
