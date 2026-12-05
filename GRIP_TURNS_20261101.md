# First-bend collision and tire saturation

Run: `launcher_run-generated_20261101T031800_872212Z`.
The car aligned with the initial straight, then ran wide in the first bend about
3.8 s after launch. Map fits stayed fresh. This was an actual recorded collision.

The actuator followed increasing steering requests, but yaw response fell. At
19.261 s, measured speed was 3.309 m/s and applied angle about -0.313 rad. A no-slip
0.33 m-wheelbase model predicts -3.25 rad/s; measured yaw was only -1.35 rad/s.
Later, applied angle reached about -0.390 rad while yaw remained near -1.48 rad/s.
The prior controller's successful first-bend traversal at about 3.23 m/s achieved
roughly -2.08 rad/s with only -0.208 rad applied angle. More steering produced less
turning in the failed attempt. This is consistent with front-tire saturation.
No direct tire-slip signal was recorded, so an exact slip/friction coefficient
cannot be established from these observations.

The last added yaw-rate boost and shortened curve lookahead were too aggressive.
Treating reduced yaw response as a request for more steering worsened the turn.
The 8 m/s² cornering assumption was also too optimistic for that response. The
previous successful traversal demonstrated lateral acceleration around 6.7 m/s²;
the new 6 m/s² planning budget provides some reserve below that observation.

## New candidate

Select **`track3_grip_aware_turns_20261101`** on the existing saved map.

| Setting | Previous experiment | New candidate |
| --- | --- | --- |
| Racing line | Existing optimized line | Byte-identical |
| Straight / turn speed ceiling | 12 / 12 m/s | Unchanged |
| Planned peak speed | 10.008 m/s | 9.839 m/s |
| Cornering budget | 8 m/s² | 6 m/s² |
| Planning friction / grip fraction | 1.1 / 0.96 | 0.75 / 0.96 |
| Planned coast/deceleration | 4.5 m/s² | 6 m/s² |
| Added yaw feedback / curve-lookahead cap | 0.3 / 0.8 rad | Both disabled |

The braking budget uses the approximately 6 m/s² coast measurements, with reserve
below the roughly 7.2 m/s² response fitted in the later run. It preserves nearly
the same straight peak while allowing a lower corner entry speed. This remains
an empirical planning choice, not exact recovered Unity tire physics.

The smoother inverse-response speed controller remains enabled. Positive
acceleration is tapered as current lateral demand approaches the cornering
budget, using an elliptical acceleration reserve. At the peak it requests
maintenance throttle; full acceleration becomes available again as the turn
unwinds. This is neither a predictive-stop gate nor a forced corner-speed floor.
Existing completion-mode behavior remains enabled.

The combined acceleration budget is approximately 7.06 m/s², so the envelope also
reserves grip when braking and turning together. It does not assume independently
available maximum braking and maximum cornering at the same instant.

The new envelope's model lap estimate is 11.444 s and its minimum corner target
is 2.073 m/s. These are model values, not expected or measured simulator lap times.
The previous near-stop problem reached below 1 m/s; lower planned grip does not
mean deliberately commanding those near-stops.

The harmful steering boost has also been rolled back in the earlier selectable
experiment, but that experiment retains the old 8 m/s² envelope. Use the new
candidate for this test.

## Verification

The copied line passed geometry checks. Recomputed periodic speeds passed the
combined-acceleration and steering-rate checks, and generated-replay loading
verified the artifact/configuration agreement. Delayed/noisy longitudinal tests
pass with both 4.5 and 6 m/s² planned braking and perturbed plant responses.
The installed controller initialized disabled on an isolated ROS domain without
publishing commands. The package was built; no Unity driving was performed.

Reset to the original map start and run the new candidate with **Trust planned
speed profile** checked. Closed-loop grip behavior still requires user validation.
