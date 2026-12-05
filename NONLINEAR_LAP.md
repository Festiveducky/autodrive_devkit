# Periodic nonlinear lap planning and track_3 investigation

Choose **Nonlinear optimal control (periodic lap)** in the launcher for new
generation. Original, Straight-line sprint, and Minimum lap time (multistart)
remain selectable; Original remains the default. Saved replay uses its archive.
No simulator was driven during this investigation.

## Objective and model

`nonlinear_lap.py` jointly optimizes periodic spline offsets and squared speeds
`w = v²`. This is a spatial kinematic optimal-control transcription, solved with
SLSQP. Its objective is only total lap time, `sum(2*ds/(v_i+v_j))`; there is no
reward for smoothness, straightness, peak speed, or reaching a reporting target.
The approach is a direct finite-dimensional transcription of an optimal-control
problem ([background](https://web.casadi.org/docs/#optimal-control-with-casadi)).

Each segment uses `j = (i+1) mod N`, including the final segment into the first:

- Longitudinal dynamics: `a_i = (w_j-w_i)/(2*ds_i)`.
- Steering: `delta_i = atan(wheelbase*curvature_i)`.
- Acceleration and deceleration bounds, configured speed and turn caps.
- Lateral acceleration and a combined longitudinal/lateral friction circle.
- Steering slew, using the larger endpoint speed conservatively.
- Corridor offset bounds and full-body map clearance at collocation points.

All states close periodically. There is no `v(0)=0` condition. Initial stationary
acceleration is the runtime controller's responsibility; rolling laps use the
same spatial reference at the measured current speed. Low-speed acceleration
cannot reset just because unwrapped progress passes another lap length.

The first 35% of the search budget establishes a feasible incumbent through the
existing multistart method; the rest is reserved for joint path/speed NLPs at two
resolutions. Squared speeds are scaled by the configured maximum speed squared.
Geometry queries are cached across speed-state finite differences.

A feasible solver proposal is still only a proposal. A retained route must beat
the incumbent after recomputing the executable dense periodic envelope and pass
independent full-body, curvature, steering-slew, acceleration, braking, friction,
seam and intersection checks. Runtime continues to compute that same envelope;
coarse collocation speeds are not directly played back. This prevents claiming
an improvement that disappears on the actual reference. Expiration or a bad
solver result retains the best independently validated route.

This is a local kinematic NLP. It does not identify tire slip, prove a global
optimum, model all throttle transients, or establish an achieved simulator time.

## What the recorded crash shows

Source: `diagnostics/launcher_run-generated_20261031T164456_373239Z`, track_3.
`scripts/audit_rolling_laps.py` reads existing JSONL only and produces a report
and plot; it never imports a driving node or publishes commands.

Both recorded lap seams were healthy: measured speeds were 6.805 and 6.866 m/s,
requested speeds 7.513 and 7.511 m/s, and tracking errors 0.00974 and 0.00958 m.
The evidence does not support a zero-speed reset at the start/finish line.

At controller stamp 101.0375 s, the obstacle guard interrupted tracking while
path error was about 0.033 m and measured speed about 4.445 m/s. Repeated
interruptions followed. A later observer snapshot reported a wheel-based speed
of 1.389 m/s while evaluation ground truth reported 3.584 m/s; these are observer
snapshots, not a synchronized motor-identification dataset. Map-pose receipt age
ultimately grew to 0.635 s and estimated tracking error to 0.559 m. The collision
ended the session after two completed laps.

Healthy tracking error p95 over the run was 0.135 m. Pure pursuit therefore has
some tracking error even before the terminal interruption; it cannot be declared
faultless. These logs establish a failure sequence, not a unique crash cause.

Two concrete control changes address problems visible in this sequence:

1. A rolling recovery target uses the larger of the previous speed command and
   measured rolling speed, bounded by the profile. A supervisor's zero-throttle
   interruption can no longer pin the subsequent recovery reference at zero.
2. Racing PI control immediately accepts falling speed bounds. A second
   deceleration ramp cannot hold its internal target above the planner's braking
   envelope. Excess-speed correction may reduce throttle without waiting for the
   continuous throttle fall limiter. Rising targets still ramp; curvature,
   obstacle, freshness, and fault supervision remain active. Mapping retains its
   existing continuous-speed smoothing behavior.

Synthetic tests cover three rolling laps, coast/recovery across controller
generations, PI corner entry and lift-off, invalid/expired NLP output, frame and
direction changes, and a joint NLP improvement without help from the warm start.
These checks do not reproduce Unity's complete tire and localization behavior.

Final verification: 132 offline/ROS-mocked regression checks and 17 Windows GUI
checks passed. All ten saved-profile checksum sets verified, source compilation
and whitespace checks passed, and the refined generated route passed
`load_generated` without starting a driver. The checks never launched Unity or
published a driving command.

## The 11-second benchmark is still unmet

The user's [MonacoF1 reference](https://www.youtube.com/watch?v=L0XfY58z5fg)
is linked from the [official ICRA 2026 results](https://autodrive-ecosystem.github.io/competitions/roboracer-sim-racing-icra-2026/#results),
which report 11.00 s best lap and zero collisions. The video playback was not
available through the web fetch; no video-derived throttle trace is claimed.

On the recorded track_3 route, the current limits predict 12.6627 s and a
7.743 m/s peak; the recorded rolling lap was about 13.948 s. One 90-second offline
search retained a 12.6271 s line. That small gain came from the warm start; the
joint NLP did not retain a further improvement on this track in that budget.
It is not a competitive result or a claimed solution to the 11-second objective.

Fixed-path sensitivity, without changing the runnable controller:

| Hypothetical change | Model lap (s) | Model peak (m/s) |
| --- | ---: | ---: |
| Recorded limits: acceleration 3.5, deceleration 1.6, lateral 6.4 m/s² | 12.663 | 7.743 |
| Deceleration 3 m/s² | 11.938 | 8.485 |
| Deceleration 5 m/s² | 11.661 | 9.268 |
| Acceleration 6 m/s² only | 12.606 | 7.790 |
| Lateral acceleration 8 m/s² only | 11.950 | 7.918 |
| Acceleration 6, deceleration 5, lateral 8 m/s² | 10.474 | 10.146 |

These scenarios identify sensitivity, not validated physics or recommended
tuning. Increasing acceleration alone offers little because early braking caps
straight-line speed. The last scenario is compatible with the reference's
reported speed range, but its limits still need measurement and tracking checks.

An older local longitudinal audit (`pace_sim_time_20261026T001923Z`) reports
5.38/5.89/6.89 m/s² coast deceleration percentiles from just nine samples. Its
powered motor fit was rejected. That is insufficient evidence to adopt 5 m/s²
deceleration or use a new throttle feedforward law.

## Next user-operated test

Use the launcher's **Calibrate accel/coast (3 m/s)** button for the first
supervised trial. [Calibration steps](CALIBRATION.md) explain placement,
Autonomous/Connect, automatic recording, and Stop. The trial records wheel and
scan speeds, raw sensors, simulation stamps, and applied throttle/steering;
evaluation ground truth is recorded separately and never controls the car.
There is no need to locate a simulator Data Recorder or time the throttle by
hand. The first trial stays at 3 m/s and does not automatically repeat.

`report.json`, `samples.csv`, and `telemetry.jsonl` persist in a new
`diagnostics/launcher_calibrate_*` directory. A successful reviewed calibration
should replace the uncertain longitudinal prior before generating and testing a
competitive candidate; this button never applies new limits itself. The existing
`scripts/identify_longitudinal.py` remains available for older powered/coasting
ROS bags. Cornering limits require separate evidence. After calibration, the user
should run at least three rolling laps and compare measured times, tracking
error, saturation, and localization continuity with the 11 s benchmark.
