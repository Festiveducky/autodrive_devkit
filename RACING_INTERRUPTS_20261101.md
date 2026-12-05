# Runtime interruption review

The user requested continued racing through predicted collision/tracking failures.
`race_completion_mode` is now enabled automatically for generated races using
the revised EKF motion pipeline, including `track3_fullspeed_physics_20261101`.
The path and speed-profile artifacts are unchanged. Archived saved runtimes and
mapping/calibration behavior are preserved.

## Latest failure

`launcher_run-generated_20261101T022132_968343Z` first faulted at simulator time
28.8573 s with estimated tracking error **0.65018 m**, just over the old **0.65 m**
stop threshold. Heading error was -0.5236 rad and estimated speed 0.706 m/s.
No collision had been recorded at this fault. This was the tracking-error gate,
not proof of actual contact.

An upstream issue was present as well: at 28.2666 s the map fit was rejected by
the separate yaw/confirmation logic, despite a translation correction of only
about 0.176 m. Its yaw correction was 0.217 rad. Raising the translation gate
to 1 m had left that yaw gate and repeated-confirmation machinery active. Later
fits lost overlap. Removing the tracker stop alone would not repair that pose.

## Removed interruptions in this mode

| Previous restriction | New behavior |
| --- | --- |
| Tracking error above 0.65 m | Keep following; report the error. |
| Heading error above 1.2 rad | Keep steering toward the route. |
| Predicted body clearance below margin | No runtime stop. |
| LiDAR obstacle inside stopping preview | No preview-based throttle interruption; effective obstacle guard is off. |
| Initial body-clearance refusal | No refusal based on predicted clearance. |
| Startup capture speed cap | Follow the existing planned envelope. |
| Heading/progress projection rejection | Select the nearby route using position/heading scores; continue through deviations. |
| 0.9 s matched-map-pose expiry | Incrementally propagate fresh EKF motion; apply the next available map correction. |
| Extra post-fit translation/yaw confirmation gates | Accept a locally valid scan fit without repeated confirmations. |
| Raw scan-odometry health veto on map matching | Use the independently available EKF prior. |
| Finite EKF velocity discarded solely because variance exceeds 1 | Continue using the finite estimate. |

The scan matcher still needs actual usable geometry, residuals and overlap to
produce a pose. Rejected fits are not invented measurements; EKF motion continues
between available corrections. This mode does not guarantee correct localization
or successful recovery from a real driving deviation.

## Remaining interruptions and bounds

- Manual Stop, an actual recorded collision, reset/time rollback, or process exit.
- Missing current motion/scan/steering inputs, non-finite inputs, or no valid
  controller command. A command lease is still bounded if the controller stalls.
- Physical steering/throttle bounds and the existing speed envelope.
- Initial map/route matching before arming; immutable artifact validation.

The build and focused checks passed without driving the simulator. The next user
run uses the same candidate. Keep **Trust planned speed profile** checked. The
LiDAR-guard checkbox does not reinstate preview stops in this mode; the effective
setting is recorded as false in controller status. Status must show
`race_completion_mode: true` to identify this behavior.
