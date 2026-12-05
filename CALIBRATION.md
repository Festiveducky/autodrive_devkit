# Acceleration and coast calibration

The launcher buttons **Calibrate 3 m/s** and **Calibrate 4 m/s** each record one supervised
straight-line trial. The car supplies its own throttle pulse, releases the
throttle, and records the coast to standstill. No manual throttle timing, saved
map, generated route, or simulator Data Recorder is needed.

## First test

1. Stop any current run and wait for the car to stop. Reopen the updated launcher:
   `python autodrive_devkit/racing_gui.py` from the repository root.
2. Select track_3 in Unity. Position the stationary car at the beginning of its
   longest straight, centered and facing along it. Manual mode is fine for
   positioning; switch to **Autonomous** before the test. Resetting is optional
   if the reset position already provides a clear straight.
3. Click **Calibrate 3 m/s**, beside **Refresh saved laps**, for the first trial.
   After review of the initial trial, click **Calibrate 4 m/s** for the bounded follow-up.
4. Press Unity **Connect** when the launcher says the bridge is ready.
5. Leave the controls alone while watching the car. The test requires two seconds
   stationary, straight steering, fresh telemetry and at least 8 m clear ahead
   inside a 1.1 m wide straight tube. If those conditions are missing, it waits
   at zero throttle and prints the reason.
6. It accelerates toward the selected speed and then coasts with zero throttle until stationary.
   It may release early for clearance, distance, or pulse duration. There is one
   trial per click, with no automatic repeat or higher-speed attempt.
7. Wait for **Calibration: completed** and **Calibration files saved**. Tell the
   assistant that it finished, or provide the final message if it refused/aborted.

The existing **Stop** button releases throttle. This test has no active braking
or steering around corners, so choose a straight with room to coast and supervise
it. Do not reset, change driving mode, or manually steer during the recording.
If repositioning is needed, stop the session first and start another trial.

## Recorded files

Each click creates a new local folder under
`autodrive_devkit/diagnostics/launcher_calibrate_<timestamp>/`:

- `samples.csv`: phase, simulation time, commanded/applied throttle, steering,
  yaw rate, wheel/scan speeds and bounded IMU-assisted velocity (`motion_speed_m_s`),
  clearance and estimated travel.
- `telemetry.jsonl`: individual sensor timestamps and wall receipt times, raw
  LiDAR scans, encoders and IMU, feedback and command-ownership status.
- `report.json`: result/reason, achieved peak speed, travel, coast estimates,
  sample counts and review flags. It never applies new racing settings.
- `odometry/` and child logs/parameter files: sensor frontend evidence and exact
  configuration. All files persist through the Docker bind mount onto Windows.

Simulator odometry is recorded as **evaluation-only** for cross-checking. It is
not used for speed control, state transitions or clearance supervision. The
frontend uses the same explicit 0.059 m/encoder-unit vehicle prior as the recent
track_3 runs; calibration does not overwrite the global encoder calibration.

## Limits and validation

The pulse ramps at 0.2 throttle units/s, reaches at most 25% throttle, and lasts
at most four simulation seconds. It ends on target speed, short remaining
clearance, estimated powered travel of 7 m, or timeout. The coast is limited to
eight simulation seconds and must show a full stationary second to complete.
Clearance planning uses the existing provisional 1.5 m/s² coast assumption,
latency allowance and extra room. It is a precaution, not an identified stopping
guarantee. The first trial remains at 3 m/s until its data are reviewed. Selecting
4 m/s does not waive any clearance limit: an early release is a valid result,
not a reason to override a guard.

Turning, unexpected steering, a collision/reset, stale sensors, clock reversal,
an interruption after motion starts, or lost exclusive command ownership latch
zero throttle. Missing initial inputs simply wait. Stop and failures do not
rearm the pulse. Bridge command freshness remains enforced independently.

The session owns only its bridge and sensor frontend and rejects an existing
driving stack. The launcher keeps the normal single-session lock and Stop/close
behavior. Saved paths, controllers and records are not modified.

Offline checks exercise the complete pulse/coast lifecycle, refusal and fault
cases, simulation clock handling, LiDAR tube geometry, speed-source separation,
coast summary extraction, GUI dispatch/busy state and launcher shutdown. These
are synthetic/mocked checks; no simulator was driven to validate this feature.

Console equivalent for a user-operated trial:

```powershell
python autodrive_devkit/racing_gui.py --cli calibrate --track track_3
python autodrive_devkit/racing_gui.py --cli calibrate --track track_3 --calibration-speed 4
```

The initial track_3 trial and the new velocity observer are documented in
[Track 3 calibrated candidate](TRACK3_CALIBRATED_20261031.md).
