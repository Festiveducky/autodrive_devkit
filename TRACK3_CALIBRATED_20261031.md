# Track 3: velocity correction and calibrated planning candidate

The user-operated recording `launcher_calibrate_20261031T174124_774852Z`
completed without collisions. Peak evaluation speed was 3.2742 m/s. The IMU
reported median coast deceleration 5.8673 m/s² over the moving coast; the
independent evaluation-speed trace gave 5.8893 m/s². Wheel speed reached zero
while interpolated evaluation speed was still 1.4325 m/s. Scan velocity also
became unavailable when the straight corridor lost longitudinal observability.

## Velocity correction

`longitudinal_velocity.py` integrates timestamped longitudinal IMU acceleration
between gated wheel and accepted scan corrections. It compares the frontend's
100 ms averaged wheel velocity at its midpoint, rather than treating that delayed
average as instantaneous speed. A sudden wheel collapse inconsistent with the
inertial prediction is rejected. Bias learning occurs only near standstill with
small acceleration/yaw and a consistent speed estimate.

An estimate without an accepted correction expires after 0.75 s in near-straight
motion and after 0.15 s while turning. IMU gaps, invalid acceleration, future
measurements and missing history invalidate the bridge. This is a short-term
observer, not an indefinitely valid dead-reckoning source or a validated tire-slip
model. Full-speed behavior in corners still requires user-operated verification.

The sensor frontend publishes the result separately on
`/local_odometry/longitudinal_twist`. New generated controllers explicitly enable
`use_imu_speed_observer`. A matching frontend flag is passed by the session.
The tracker uses this velocity for pose propagation, speed feedback, and pursuit
lookahead, and refuses to substitute an expired estimate with a false raw zero.
Measurements above a low verification speed cap remain visible to feedback.

During scan rejection, a valid bounded estimate also supplies translation to the
ICP prior. Predicted odometry is published on a separate prediction topic; it is
not an accepted LiDAR measurement or an extra EKF observation. The map localizer
may use this prediction as initialization but must still pass independent scan
matching. Existing pose-age, clearance, collision and command-freshness gates remain.
`tracking_valid` continues to describe accepted scan evidence;
`motion_prediction_valid` separately describes a short inertial bridge.

Replaying the original raw encoders, IMU and accepted scan velocities in recorded
receipt order gives moving-speed RMS error **0.0826 m/s**, versus **1.0333 m/s**
for raw wheel velocity. The observer produced zero false-stationary samples while
evaluation speed exceeded 0.5 m/s; raw wheels produced nine. The maximum observer
speed error during motion was 0.1812 m/s. Evaluation truth was used only to score
the replay and was never supplied to the observer. This is one recorded trial,
not fresh simulator validation.

Replay report/plot: `diagnostics/longitudinal_replay_20261031_raw_encoders/`.
Reproduce offline with:

```bash
PYTHONPATH=. python3 scripts/replay_longitudinal_velocity.py \
  diagnostics/launcher_calibrate_20261031T174124_774852Z NEW_OUTPUT_DIRECTORY
```

## Candidate parameters and results

The new candidates use coast deceleration **4.5 m/s²**, below both measured
low-speed estimates. Acceleration remains **3.5 m/s²**, below the roughly
4.05 m/s² median powered acceleration in the trial. A single ramped-throttle
trial does not identify a full motor/drag law, so no new throttle feedforward fit
or higher maximum throttle is claimed. Lateral acceleration stays 6.4 m/s²;
grip fraction, friction, full-body clearance, steering angle and slew limits retain
the original track_3 settings. No higher cornering limit was inferred from a
straight-line test.

Both generated paths are under map
`launcher_map_20261031T163236_351250Z_e1d4db3867f74d08`:

| Generated folder | Purpose | Model lap | Model peak |
| --- | --- | ---: | ---: |
| `track3_velocity_check_3mps_20261031` | Full-route observer verification | 19.466 s | 3.00 m/s |
| `track3_calibrated_experimental_20261031` | Experimental performance candidate | 11.261 s | 9.705 m/s |

The experimental route was optimized from the previous validated track_3 route
using periodic nonlinear optimal control with a 180 s search budget. Its warm
start retained the improvement; the joint NLP did not retain a further gain in
that budget. Previous geometry and old limits estimated 12.663 s. Previous
geometry with the new braking limit estimated 11.711 s; reoptimized geometry
estimated 11.261 s. This distinguishes the changed vehicle assumption from the
additional path improvement. It does not establish an achieved 11 s lap.

The route is 57.722 m long, has no self-intersection, and closes periodically.
Minimum dense full-body map clearance is 0.2417 m against a required 0.1950 m;
the 0.0467 m difference is surplus beyond the configured allowance. Planned
steering slew is 1.1493 rad/s under the 1.15 rad/s limit. Both variants pass
`load_generated` map/path/configuration/speed-array validation. Their geometry is
identical; the verification variant recomputes its own capped speed envelope and
plots. Saved profiles were not replanned or overwritten.

The faster candidate extrapolates braking measured below 3.3 m/s to higher
speeds, so its metadata explicitly marks high-speed calibration as outstanding.
It is an experimental artifact, not the recommended immediate full-speed test.

## Next user-operated checks

Update after the 4 m/s trial (`launcher_calibrate_20261031T182500_507060Z`):
evaluation peak was 4.4126 m/s, IMU median coast deceleration 5.9991 m/s², and
evaluation-speed linear coast fit 5.9792 m/s². Live corrected-speed moving RMS
error was 0.0941 m/s. There were no collisions. The session incorrectly aborted
when the rejected raw wheel stream aged out, despite a fresh corrected motion
stream. The calibration readiness guard now requires corrected motion and
excludes stale raw speeds from its conservative speed maximum. Genuine corrected
motion expiry, stale scan/IMU, and command-ownership failures still disarm it.
The original aborted report is preserved; `analysis.json` documents the usable
coast evidence including recorded stationary ground speed after the abort.
This trial does not need repeating for that diagnosis. The next step is the
3 m/s full-route check below, before attempting the experimental speed envelope.

1. Reopen the updated GUI, select track_3 and its saved map, then select
   `track3_velocity_check_3mps_20261031`, reset Unity to the map's original track
   start, select Autonomous, choose **Run generated path** and Connect. Run three
   laps to check rolling seams, steering, observer validity and localization.
2. Braking evidence beyond the observed 4.4 m/s and clean tracking are needed before testing
   the 9–10 m/s candidate. A straight-line test does not establish cornering grip.

No actual simulator driving was performed by the agent. Tests used synthetic
data, recorded replay, mocked lifecycle calls and isolated non-actuating sensor
transport. Windows GUI checks passed with the native map-preview test isolated
after its previously observed intermittent Tk failure.
