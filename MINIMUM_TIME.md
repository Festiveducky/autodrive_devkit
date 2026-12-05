# Minimum lap time (multistart)

The separately selectable [Nonlinear optimal control planner](NONLINEAR_LAP.md)
jointly optimizes periodic path and speed states. That guide also records the
track_3 controller audit and distinguishes model estimates from the 11 s goal.

For a complete end-to-end tutorial with equations and locally defined symbols,
see [How the 12.1423-second lap works](CORE_ALGORITHM_12_1423S.md).
That case study distinguishes the shared warm-start/knot improvements from the
later direct search, which did not retain a further improvement in that run.

Reopen `racing_gui.py`, choose the track name and **Minimum lap time (multistart)**,
then press **Map and race**. This third mode is available alongside Original and
Straight-line sprint. Run saved uses its archived generator and controller.

```powershell
python racing_gui.py --cli map --track track_1 --laps 3 --generator minimum_time
```

The objective is the shortest estimated lap, with no straightness or curvature
preference. A 6.5 s target is recorded in the report, but does not prescribe apexes,
change vehicle limits or stop the optimizer from finding a still faster line.
Longer tracks use the same algorithm even if a 6.5 s lap is infeasible.

## Search

1. The existing lap-time SQP establishes a competitive, validated initial line.
2. A direct nonlinear optimizer explores three coarse line shapes: that initial
   line, a line closer to the reference, and an inward-biased line derived from
   local curvature. These are generic search starts, not exported routes.
3. Periodic spline controls are refined through 12, 24, 48 and 96 controls, capped
   by the corridor's knot count. Coarse controls move entire entry/exit regions;
   fine controls adjust apexes and steering transitions.
4. Every score recomputes the periodic velocity envelope and integrates travel
   time. Acceleration, coasting deceleration, combined grip, maximum speed and
   steering slew all influence the score. The velocity envelope solves reachable
   speed and remaining grip together, as in the sprint mode.
5. Only candidates improving the independently sampled time and passing dense
   full-body clearance, steering, seam and intersection checks replace the best
   line. A solver's claimed success does not authorize a route. A time-limited or
   unsuccessful search retains its best validated line.

The search uses SLSQP on reduced periodic control variables. Precomputed spline
responses make evaluations independent of the original knot count in their
optimization dimension. Sparse body collocation guides the search; the dense
validator remains the export gate. No simulator ground-truth position or
track-specific coordinates enter the planner.

The default soft search budget is 180 seconds, including the initial SQP phase.
The SQP warm start, steering smoothing, knot refinement and direct search share
the deadline. Expiration retains the best independently validated line. Individual
solver calls are capped by the remaining budget and five seconds. The session's
external planning timeout remains the hard limit, with 25 percent reserved for
validation, artifact writing and plotting (up to a 180-second search by default). Offline
`plan_lap_time --generator minimum_time` also accepts `--search-seconds`,
`--iterations`, and `--target-lap` for a longer search or a different reporting
target. Physical/controller limits still come from the supplied configuration.

The runtime uses the same velocity strategy and physical limits as the offline
planner. It retains the measured-speed PI loop, actuator preview, steering
calibration, localization gates and command watchdog. Faster clean records freeze
the selected strategy and runtime. Replay validation reads that strategy when
verifying the saved envelope; older archives without the field use Original.

This implementation is a constrained local multistart search, not a proof of a
global optimum. An estimated 6.5 s lap, if found, would still require fresh clean
simulator laps to establish actual performance.

## Offline validation

On the saved first-map corridor, with the same vehicle limits:

| Generator | Estimated lap |
| --- | ---: |
| Original | 7.176 s |
| Straight-line sprint | 7.210 s |
| Minimum lap time | 7.080 s |

The third mode improved on its 7.176 s warm start, then retained that validated
candidate when the 180-second budget expired during the 96-control refinement.
The 6.5 s target was not reached. Minimum full-body clearance was 0.20695 m,
above the required 0.19503 m; peak planned steering rate was 0.93835 rad/s,
below the 1 rad/s limit.

A separate saved second-map check returned a valid 11.636 s estimate against a
12.048 s input-line estimate. Its direct search exhausted a 120-second test budget
without improving its warm start. This checks application to a different map;
it does not establish a global optimum or a measured lap-time improvement.

The exported curves were reloaded through the runtime path validator, and their
runtime velocity envelopes matched the saved profiles exactly. All 81 focused
tests passed, including frame/direction changes, invalid solver proposals,
deadline fallback, session selection and archive-envelope verification. The GUI's
three choices were also instantiated and checked.

For the first-map candidate, removing only the steering-rate constraint in an
offline diagnostic left its estimate unchanged. Relaxing acceleration and braking
gave 6.436 s on that same line. This identifies a model bottleneck; those relaxed
limits are diagnostic only and are not deployed. Establishing greater usable
acceleration or braking would require measured vehicle evidence.

Evidence: `diagnostics/minimum_time_comparison/comparison.json` and `comparison.png`.
The script beside them reproduces profile verification and the comparison plot.
No simulator driving was performed for these checks.
