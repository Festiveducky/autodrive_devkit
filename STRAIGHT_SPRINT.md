# Selectable racing path generators

Launch `python racing_gui.py`, select the track name, then select a **Mapping path
generator** before pressing **Map and race**. Choose `track_1` for the first map.

- **Original (minimum curvature + lap time)** retains the existing mapping,
  minimum-curvature seed, lap-time SQP and velocity envelope. It remains the default.
- **Straight-line sprint** explores lines with long nearly straight sections and
  connected bends, then refines them for modelled lap time. It uses its own
  acceleration/braking envelope with the same physical limits.

**Run saved** always replays the selected archive's path and controller; the
mapping selector does not replan a saved record. Reopen the GUI after updating
the source. The launcher builds the current runtime before the next mapping run.

Console equivalent:

```powershell
python racing_gui.py --cli map --track track_1 --laps 3 --generator straight_sprint
```

## Geometry and velocity design

Both generators work on the extracted periodic corridor and retain dense full-car
footprint, steering-angle, steering-rate, seam and self-intersection validation.
The sprint mode adds an integrated `0.03 * log(1 + (curvature / 0.1)^2)` penalty
to the local timing objective. Its reweighted quadratic steps penalize small bends
strongly, allowing turning to concentrate into connected curves. This is an
exploration objective; a later time-only phase can improve corner exits. Only a
validated candidate with lower estimated time than the initial seed replaces it.
The fastest feasible candidate encountered is retained, including after knot
redistribution. No track-specific apex coordinates or named corners are used.

The sprint speed envelope solves each segment's reachable squared speed together
with its remaining friction-circle acceleration. It applies acceleration and
coasting-deceleration passes around the entire periodic loop until convergence.
The larger endpoint curvature bounds lateral force over each sampled segment.
Steering slew and maximum speed also cap both endpoints. The runtime regenerates
this same envelope at the selected pace; the existing measured-speed PI loop,
actuator response preview, watchdogs and localization gates execute it. This
changes the velocity planner, while retaining the actuator controller calibration.

`report.json` identifies the generator and velocity strategy, records validation,
estimated time, and reports total/longest near-straight distance (curvature at most
0.1/m) and peak speed. The threshold describes diagnostics, not an extra safety
limit. Path and speed comparison plots are saved with the planning artifacts.
Automatically saved faster clean laps freeze the chosen controller strategy and
runtime for replay.

This is a local, model-based planner. Longer straights can require tighter turns
and need not reduce total lap time. Offline estimates are not simulator results;
fresh mapping quality, localization, actuator response and grip affect the actual
lap. In particular, this implementation does not establish a 6.5-second lap.

## First-map offline check

Using the frozen `track1_7p4266_stable` map/corridor with current
`racing_combined.yaml` physical limits:

| Metric | Original | Straight-line sprint |
| --- | ---: | ---: |
| Estimated lap | 7.176 s | 7.210 s |
| Longest near-straight | 6.240 m | 6.914 m |
| Total near-straight distance | 7.039 m | 8.513 m |
| Peak planned speed | 5.769 m/s | 5.782 m/s |
| Dense geometry validation | Pass | Pass |

The new line is straighter but slightly slower in this model comparison. The
original remains the default. No simulator was launched for these checks.
Evidence is in `diagnostics/straight_sprint_track1_comparison/comparison.json`
and `comparison.png`; both candidate directories retain path, profile and planner
reports. The original used a 15-iteration ceiling and terminated early; the sprint
used a 30-iteration ceiling for straight exploration followed by timing refinement.
