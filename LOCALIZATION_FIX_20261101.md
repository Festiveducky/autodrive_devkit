# Full-speed localization changes

Update after `launcher_run-generated_20261101T021701_907596Z`: at the user's
request, the map-position innovation gate for the EKF generated-run mode is now
**1.0 m**, increased from 0.15 m. Corrections within that translation gate no
longer require three repeated confirmations solely because of their displacement.
The existing yaw and scan-fit checks remain. Stop the frozen session and start
the same candidate again so the launcher rebuilds the updated code. The profile
and path are unchanged. The targeted map-matching suite passed (26 tests).

The path and `speed_profile.npz` in `track3_fullspeed_physics_20261101` are
byte-identical to the snapshots in both user-operated attempts:

| Run suffix | Trust profile | Evidence before the final failure |
| --- | --- | --- |
| `20261101T015851_461145Z` | off | At 106.858 s, evaluation speed 10.217 m/s versus controller 8.228 m/s; estimated longitudinal position lag about 1.54 m, increasing toward 1.98 m before collision. Steering was not saturated. |
| `20261101T015942_870606Z` | on | At 27.008 s, evaluation speed 8.969 m/s versus controller 6.999 m/s; longitudinal lag grew toward 0.93 m during the stop. Map corrections became large before the clearance fault. |

Position comparisons align the evaluation-only simulator coordinates to the
initial map frame and account for the documented IPS mounting offset. Packet
time is approximated from the contemporaneous lap-state timestamp. These are
recorded snapshots, not a complete raw-sensor replay or proof of a unique cause.
The original recordings are preserved. Additional reports are stored as
`localization_diagnosis_20261101.json` in each run, with a comparison plot at
`diagnostics/fullspeed_localization_20261101.png`.

## What changed

For generated races that enable the IMU speed observer:

- The local EKF now fuses corrected forward speed and gyro rate at 50 Hz.
  Integrated scan pose is removed as an additional local position measurement.
  This avoids feeding the same scan-derived longitudinal drift into multiple
  stages. The immutable-map scan matcher remains the global pose correction.
- Map matching propagates with integrated **filtered EKF twists**, rather than
  scan-odometry position differences. Integrating twists also avoids converting
  a revised EKF pose into fictitious travel. Missing motion intervals are bounded.
- The controller uses filtered EKF forward speed when propagating the matched
  map pose to current time. It still obtains its absolute map pose from LiDAR
  localization; this is not an uncorrected odometry-only controller.
- Consistent positive wheel motion supported by straight-line IMU acceleration
  can recover an underestimated speed. Locked-wheel zeros and wheel spin-up
  inconsistent with acceleration cannot trigger that recovery. Scan fits with
  condition number above 50 do not independently anchor longitudinal speed,
  even when their pose fit passes the broader scan-matching checks.
- Map matching processes the newest ready scan under load. The local EKF no
  longer rewinds integrated scan-pose measurements. Both reduce avoidable delay
  without loosening the global map-matching or clearance bounds.

The EKF is still a local motion filter. It cannot measure travel along a
featureless straight from parallel walls alone. Its input handling must be
correct; more filtering of a biased measurement would preserve the bias.

The path, speed envelope, wall margins, pursuit settings and PI gains were not
retuned. Frozen saved profiles retain their archived runtime. Mapping and
standalone calibration retain their existing EKF configuration.

## Verification and next run

Focused tests cover recorded 3/4 m/s braking, positive-wheel recovery, spin-up
rejection, timestamp gaps, curved EKF motion, revised EKF poses, controller source
selection and launch wiring. Existing map-matching/ROS transport checks passed.
An isolated ROS-domain check of the actual robot_localization EKF received 151
filtered messages at 50 Hz and recovered the supplied 8 m/s and 0.5 rad/s inputs.
It published no actuator commands. The package was built without driving Unity.

Raw high-speed IMU/encoder events were not recorded in the two failed runs, so a
causal replay of the full revised localization stack on those runs is not possible.
Closed-loop improvement remains to be measured by the user.

Reopen the GUI and select the same `track3_fullspeed_physics_20261101` candidate.
Check **Trust planned speed profile**, retain the LiDAR obstacle guard, reset to
the original map start, and run three laps. No new calibration or slower speed
profile is requested. New run logs should show `ekf_wheel_imu` as the controller
motion source and `integrated_ekf_twist` as the localization prior source.
