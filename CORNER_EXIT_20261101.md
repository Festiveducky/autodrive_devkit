# Corner exits and minimum-time search

The user operates Unity. No simulator driving was performed for these changes.

The latest completed recording examined was
`diagnostics/launcher_run-generated_20261101T040248_816324Z`, using
`launcher_plan_20261101T035706_978013Z_minimum_time`. This is a different line
from the previously frozen 13.3548 s record; that archive remains unchanged and
its checksums were verified again.

## Recorded cause

Pure pursuit already used `0.6 + 0.25 * speed` metres of lookahead. It did not
distinguish corner entry from exit. Curvature feedforward remains enabled;
the previously harmful yaw boost and shortened-curve lookahead remain disabled.

Replaying the PI from every recorded speed, reference, steering and control dt
reproduces all throttle commands exactly (maximum difference 0). The integral
stays negative after braking, sometimes while the car is more than 1 m/s below
target and only centimetres off the line. At stamp 54.057 s, speed was 0.326 m/s
against a 1.855 m/s target, with integral -1.121 and throttle 0.03. This is not
evidence of a path-deviation stop. Examples are preserved in
`diagnostics/corner_exit_20261101/recorded_braking_memory.json`.

`speed_braking_integral_recovery` releases negative braking memory over 0.2 s
when underspeed exceeds 0.25 m/s for a racing envelope. Steady-speed trim,
positive integral, PI gains and actuator slew limits are preserved. It does
not switch to the experimental inverse-response controller.

`geometric_exit_lookahead_gain: 0.5` can extend lookahead by up to 50% when the
planned bend unwinds toward a higher speed. It inspects the extended window
and rejects extension across a reversing or tightening bend. Feedforward
curvature and the speed reference are unaffected. Lookahead, extension fraction
and speed-loop integral are now recorded for diagnosis. Defaults in the node
remain off for older generated configurations; newly generated combined-workflow
configurations enable both features. Frozen profiles run their own runtime.

## Planner

The previous recording's planner report had zero direct-search events: the
warm-start SQP consumed the entire 180 s budget. Warm start now receives 35% of
the budget, and alternative basins receive bounded shares before finer search.
The last resolution can use all remaining time. Defaults are now a 600 s search
and a 900 s planning timeout, still editable in the GUI.

Minimum-time search now also uses the existing straightness exploration during
warm start and proposes distance-shifted apex patterns and tangent-aligned exits.
Displacements are smoothed before being scaled to corridor bounds, avoiding
knotwise clipping that creates steering spikes. Proposals and solver steps are
retained only when they improve periodic envelope time and pass the same
footprint, steering and speed-envelope checks. A later apex is an explored
choice, not a mandatory corner shape. In this run the raw shifted/tangent
proposals were not directly retained; straightness exploration and subsequent
direct optimization supplied the faster validated line.

## Selectable candidates

On the existing saved track_3 map, select:

- `track3_exit_apex_long_20261101`: new line plus both controller changes.
- `track3_exit_control_only_20261101`: byte-identical path and speed-profile files
  from the latest completed run, with only the two controller changes.

The intermediate `track3_exit_apex_20261101` is the shorter search, preserved for
comparison. The long search used a 600 s budget and finished after 519.1 s.

| Planning measure | Latest tested line | Long-search line |
| --- | ---: | ---: |
| Periodic envelope estimate | 11.1381 s | 10.7313 s |
| Near-straight distance (curvature <= 0.1/m) | 18.034 m | 19.786 m |
| Longest near-straight | 10.596 m | 9.913 m |
| Minimum planned speed | 1.632 m/s | 2.168 m/s |
| Peak planned speed | 10.056 m/s | 9.904 m/s |

Acceleration remains 3.5 m/s²; throttle rise remains 0.1/s; maximum speed remains
12 m/s. Cornering budget remains 7 m/s², steering rate 1 rad/s, braking budget
4.5 m/s², and the physical footprint and clearance configuration are unchanged.
The route has more total near-straight distance, not a longer single straight.

These are offline values, not measured or promised Unity lap times. Delayed
kinematic tests with fitted longitudinal response and nominal / 10% reduced
steering response complete two laps. On the long line, braking-memory recovery
raises minimum rolling speed from about 1.20–1.29 to 1.62–1.73 m/s; adding exit
lookahead gives 1.68–1.78 m/s. Lookahead's lap-time effect is mixed across the two
plant assumptions, which is why it remains modest and selectable. This model
does not prove real tire grip or collision-free Unity behavior.

## Verification and user test

Geometry validation, generated-replay loading, cached-envelope agreement and
GUI library visibility passed. Controller, planning, replay/session and host Tk
tests passed. The installed controller initialized disabled on isolated ROS
domain 87 with both features enabled; package build passed. Integration-test
subprocess timeout was raised from 4 to 15 s to include cold plotting imports;
its deliberately tiny search budget remains 0.001 s.

Restart the GUI to load the longer planning defaults, or refresh its lists to
use the already generated candidates. Select track_3 and its existing saved map,
then `track3_exit_apex_long_20261101`. Reset Unity to the original map start,
select Autonomous and connect, check Trust planned speed profile, and Run
generated for three laps. There is no need to generate the path again. For an
isolated comparison, use the controls-only candidate on the same reset/start.

Diagnostics and plots: `diagnostics/corner_exit_20261101/`. The reusable offline
comparison script is `scripts/check_corner_exit.py`; it does not import ROS or
send vehicle commands.
