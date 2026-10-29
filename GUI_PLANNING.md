# Planning timeouts and progress

Reopen `racing_gui.py` after this update. The **Timeouts / progress (seconds)** row
contains:

- **Mapping timeout**: maximum time allowed to complete the mapping circuit.
- **Planning timeout**: hard limit on the lap-time planner process.
  The preceding geometric seed search receives a separate budget of 25% of this
  setting and also retains only fully validated output.
- **Search budget**: time available for optimization before returning the best
  validated candidate. It must be at most 75% of the planning timeout so validation,
  result writing and plotting can finish. Defaults: 180 s search / 240 s hard limit.
- **Progress every**: interval between best-path reports, including when the
  optimizer is still working on the same candidate. Default: 10 s.

Settings are saved when starting a run and restored when reopening the GUI.
They apply to Map and race; Run saved replays its existing route without planning.

During planning, the log periodically reports the best validated estimated lap
time, route length, minimum footprint clearance, elapsed time and search stage.
The adjacent **Best validated path so far** panel draws that candidate. Before the
initial path passes validation, it shows that validation is still pending.
These are model estimates, not measured simulator lap times.

The current candidate is written atomically to `best_path_so_far.json` in the
run's `racing_line` directory. It is diagnostic-only. The normal validated route
and speed-profile artifacts are written when optimization finishes. Unsafe or
worse candidates cannot replace the preview. Search budget expiry retains a
validated line; it does not bypass validation or arming checks.

Console example:

```powershell
python racing_gui.py --cli map --track track_2 --generator original `
  --mapping-timeout 450 --planning-timeout 600 --search-seconds 400 --progress-interval 5
```

All three generators also stream detailed stage messages to the GUI log:
corridor extraction, geometric seed QPs, steering smoothing,
lap-time QPs, knot refinement, direct multistart search (minimum time), final
validation, artifact writing and preview plots. QP messages include the solve
duration, iteration count, residuals and whether the solver hit a limit.
Checking messages include footprint clearance versus the required clearance,
curvature versus its limit, and rejection reasons. Direct search reports each
resolution/start, rejected candidates and the solver's completion message.
The lap-time planner's messages are also saved in the run's `planning.log`.

A QP runtime limit applies to one proposal: at most 5 seconds, shortened when
the search budget is nearly exhausted. A limited proposal still undergoes the
full independent checks. It does not end the whole planner. Outer iterations
rebuild the local model after accepted steps; there is no fixed six-iteration
cutoff. After rejecting all scaled steps, geometric, smoothing and lap-time
searches can rebuild up to three more QPs with successively smaller trust regions,
subject to the existing iteration and time limits. Logs state each retry and the
eventual stop reason. Straight sprint first switches to pure time improvement;
minimum time additionally logs its existing coarse multistart and finer searches.

Saved maps and tuning apply to **Original**, **Straight-line sprint** and
**Minimum lap time** alike. Select a track and then a map from **Map for this
track**. Existing mapped recordings and measured lap archives appear immediately.
**Save selected map** keeps an independent map copy in `saved_maps/`; new mapping
sessions save their map there before path generation. **Generate path from map**
automatically saves the selected map if necessary, then plans without a bridge,
Unity connection, or mapping lap. Each generation has its own directory under
`generated_paths/<map-id>/`, containing the path, speed profile, controller settings,
validation report and plots. **Generated paths (model time)** lists every generator's
results for that map; selecting one previews it and prints its directory.
These results have no measured lap time and do not enter the measured saved-lap list.
To test one, select it under **Generated paths (model time)** and press
**Run generated path**. Reset Unity to the same track start, select Autonomous,
then Connect. All three generators use this action. The run uses the selected
path's recorded controller and safety settings, rather than the currently edited
GUI values; it starts localization and tracking without mapping or replanning.
The map, path and speed envelope are revalidated and copied into the run before
any driver starts. Select a positive lap count for an automatic finish, or 0 for
continuous driving and press Stop to coast to a clean finish.

Generated candidates remain in their own list. On a normally completed run (or
a clean user-requested stop), the existing clean-lap recorder skips the first
crossing and excludes collisions, faults, recovery, tracking failures and pace
changes. After disarming and stopping, a measured clean lap faster than the
track's current verified best is frozen into **Verified saved lap (measured)**.
With no existing verified lap, the first eligible clean lap becomes the record.
Slower or failed runs do not add verified profiles. Existing verified archives
and the original generated candidate are preserved.
Use **Delete…** next to **Run generated path** to remove the selected generated
candidate after confirming. Its files move into that map's `.deleted/` folder
for recovery and disappear from the generated-path list. The saved map and any
verified lap archived from the candidate are preserved. Deletion is disabled
while this GUI is busy and shares the launcher lock with other windows/runs.
The **Selected map** preview tab updates when choosing a map, showing its occupancy
image, size, direction and recorded starting position (orange dot). It reports
whether an independent saved copy is available. The **Best path** tab retains the
planning progress view. Press **Save selected map** when keeping an older recorded
map without generating a path yet; there is no need to press it before generating,
and newly mapped sessions save automatically. Saving an already saved map reuses
the same copy and does not start a new mapping lap.

The **Safety / speed** fields retain the previous defaults: wall safety margin
0.06 m, localization margin 0.10 m, maximum speed 12 m/s, lateral acceleration
6 m/s², friction 1.0, grip fraction 0.95, acceleration 2 m/s², coasting/braking
1.5 m/s² and steering rate 1 rad/s. The new turn speed cap defaults to 12 m/s,
which leaves the previous profiles unchanged. It applies to bends with curvature
at least 0.05/m (radius at most 20 m); acceleration/braking passes also slow the
approach. Cornering acceleration supplies the additional radius-dependent speed
limit. Wall safety and localization margins are additive to the full car body
and the existing discretization allowances, so the default required footprint
clearance remains about 0.195 m. **Restore defaults** restores these values.
Settings persist after reopening the GUI. They apply to new mapping/planning;
Run saved keeps the archived settings. New archives retain their route's margins
and speed settings for replay.

Two independent checkboxes also apply when pressing **Run generated path**:

- **Trust planned speed profile** (default off): use the planned speed at the
  current route position directly. Bypasses the extra speed-preview minimum,
  startup speed cap, recovery speed cap, geometric target-speed ramp, and the
  speed controller's additional steering-based corner cap and target ramp.
  Speed feedback, throttle/steering actuator limits and hard collision, body
  clearance and invalid-input/localization stops remain active.
- **Enable LiDAR obstacle guard** (default on): permits the separate confirmed
  obstacle-in-stopping-preview detector to cut throttle. Turning it off disables
  only that detector, including its scan-readiness checks. LiDAR localization and
  the map/body-clearance checks remain active.

These two choices can be changed between generated-path trials without
regenerating the path. All other tuning values still come from the selected
generated result. Effective checkbox values are recorded with the run and in
any verified archive promoted from it; existing verified replay stays frozen.

Generated runs now obtain wheel conversion from the saved map or its original
recording/archive. Legacy saved maps can recover it from their recorded source;
saving/regenerating them retains that value independently. A missing conversion
is reported rather than silently substituted from today's global calibration.

Odometry freshness tolerates up to one microsecond of floating-point timestamp
roundoff; actual future or stale sensor data still fails validation. After a
brief input interruption, the tracker can reacquire forward progress within a
travel-based window capped at 4 m and one quarter of the loop. This requires a
fresh localization pose, an interruption of at most 1 second, position error
at most 0.25 m (or the smaller configured tracking limit), and heading error at
most 0.5 rad. The normal footprint/clearance checks still follow. Both progress
trackers are synchronized and a recovery message is logged. If projection remains
unavailable for 1 second, the controller disarms with a clear projection fault
instead of leaving the session indefinitely enabled with zero throttle.

Stop requests are forwarded once, and shutdown protects child cleanup from
repeated interrupts. Child handles are retained until the processes exit; a
cleanup failure does not prevent the other owned children from being stopped.
This prevents an interrupted shutdown from leaving a bridge behind on port 4567.

The geometric search still explores curvature improvements, but racing workflows
score every fully validated seed with the selected controller's lap-time envelope
and retain the fastest one. More iterations or a longer timeout therefore cannot
discard a faster valid seed in favor of a slower curvature-only improvement.
Smoothing and timing QPs also learn dense footprint positions from rejected trials
instead of repeatedly overlooking the same clearance violations. Final exports
continue to require all geometric and tracking checks.

Verified saved laps retain their recorded encoder conversion in the manifest and
frontend parameters, independently of the current global calibration. New archives
also include a checksummed `encoder_calibration.json`; promotion prefers the
frontend's run-local calibration output, so later edits to a global file cannot
change the recorded value. Refinement and external calibration-file loading are
disabled in the archived frontend. Existing archives retain their original bytes.
Saving a lap does not change the global calibration used by other workflows.

Use **Generated parameters…** for the selected generated path, or **Saved lap
parameters…** for the selected verified lap, to inspect recorded safety/speed
values, generator, available planning budgets, calibration, solver geometry and
the full controller YAML. Verified inspection checks the archive's checksums.
The values belong to the selected record, independently of the current GUI fields.
For verified generated laps the effective controller and recorded runtime overrides
take precedence over the earlier generation settings.

**Use these settings** copies recovered values into the editable fields and
selects the recorded generator and map. Adjust values and press **Generate path
from map** to create a separate candidate. Missing historical fields are labeled
as unavailable and keep their current GUI values; the known original behaviors
of the two newer runtime switches are labeled as legacy defaults when needed.
If the original map is unavailable, select the matching map before generating.
Archived profiles and calibration are never edited. **Run saved** still uses
its frozen settings. Regeneration can return a different curve with identical
settings because the search has a time budget. Future generated records also
retain their planning timeout, effective search budget and progress interval.

**Suggest next settings…** beside the generator selector analyzes the selected map and
generator in the background. The dialog shows measured clean-lap results,
actual collision counts, clearance/tracking stops, input/localization failures,
and seconds gained or lost versus the preceding measured best. Active and
interrupted runs are not treated as failed parameter experiments. A promoted
archive and its source diagnostic run count once. Archives can provide a
measured result if their source logs have been removed. Other calibrations and
non-tunable controller configurations are excluded from comparisons.

The advisor groups repeated trials by settings and uses the median of each
successful run's best clean lap, preferring configurations without recorded
collisions or clearance stops. When your current GUI settings have clean stable
measurements, it continues from that tested configuration instead of silently
resetting other fields to an older fastest configuration. Otherwise the dialog
explicitly explains its fallback to the best measured baseline. It proposes one bounded, untested parameter
change at a time, follows measured improving directions, and halves steps
toward known collision/clearance-stop boundaries. If all measured configurations
are unstable, it first proposes more wall margin or lower cornering acceleration.
Input failures are not evidence that a parameter caused a collision. Runtime
guard switches, calibration and unrelated settings stay as in the baseline.

The proposal is exploratory; no simulator lap-time saving is predicted or
guaranteed. Different optimized curves, frozen runtime versions and execution
timing can influence outcomes. Review **Use these settings**, generate a separate
path and run it yourself. The next suggestion automatically incorporates its
completed outcome. Reports with the evidence and proposed settings are kept in
`diagnostics/tuning_suggestions/`. Inspection/proposal never launches a run or
edits a saved path.

Existing generated candidates and previous suggestion reports also exclude a
full combination from being suggested again, including candidates without a
completed run. They are never treated as measured successes or collisions.
Current GUI values and configurations attempted with input failures are excluded
from duplicate suggestions too. Once every bounded local option has been
suggested, the advisor asks you to test a pending candidate or select another
tested baseline instead of repeating one. Identical individual values can still
appear in different full combinations; the dialog states the baseline and shows
all proposed fields so that the actual experiment is clear.
