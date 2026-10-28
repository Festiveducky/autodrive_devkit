# Frozen 13.26-second profile

Recorded on 2026-10-27: **13.2597 s best, 13.2637 s last, three completed route
circuits, zero collisions**. This preserves the exact map, path, reconstructed
cached speed envelope, effective controller/odometry/localization settings,
installed Python implementation and evaluation evidence from that run.

## Replay without remapping or optimization

Select the same Unity track and vehicle, reset to its start and select Autonomous.
Stop any other driving stack. In PowerShell:

```powershell
docker exec -it roboracer-feature1-live bash /home/autodrive_devkit/src/autodrive_devkit/saved_profiles/13p26s_20261027/replay.sh --laps 3
```

Press Connect when the bridge is ready if Unity does not reconnect itself. Omit
`--laps 3` to continue racing until Ctrl+C. The controller accelerates using the
full saved envelope, with its normal one-time off-line acquisition if necessary.
Only saved-map localization and tracking run; this command does not run SLAM or
recalculate the line. Replay checks hashes and the computed profile peak before
arming. New logs go to `autodrive_devkit/diagnostics/replay_13p26s_*`, outside this
snapshot.

The launcher requires the documented ROS Humble workspace/container environment.
`manifest.json` records its Docker image ID and selected dependency versions.
The frozen runtime overrides installed Python modules through PYTHONPATH; it
still uses the installed ROS entrypoints and message/dependency libraries. The
Unity executable and Docker image are not copied into this directory.

## Verify without starting a bridge or driving

```powershell
docker exec roboracer-feature1-live python3 /home/autodrive_devkit/src/autodrive_devkit/saved_profiles/13p26s_20261027/replay.py --verify-only
```

## Contents

- `map/`: original occupancy YAML/PGM and compressed original SLAM graph/data.
  Keeping the original image filename preserves the map fingerprint.
- `route/path.npz`, `corridor.npz`, `path.csv`: the validated path and spline basis.
- `route/speed_profile.npz`: exact saved-limit envelope, including s/xy/curvature,
  velocity, length and vehicle limits; actual commands remain in the evidence.
- `controller.yaml`: portable replay settings. Lateral acceleration is **6.0 m/s²**,
  acceleration **2.0 m/s²**, coasting/braking **1.5 m/s²**, preview **0.12 s**, and
  full-profile peak **6.277766 m/s**. Encoder conversion is **0.059 m/unit**.
- `parameters/`: original startup parameter files plus the effective driver values
  after the runtime pace update. Replay rebases their output/map/path locations.
- `runtime/`: the installed Python modules used by the recorded run and supporting
  configuration. Git HEAD alone did not contain all working-tree changes.
- `evidence/`: session/evaluation JSONL and original trial script for provenance.
- `manifest.json`, `SHA256SUMS`: identity, results, environment and integrity checks.

Keep this snapshot unchanged; save improvements as a new preset. A newly mapped
track can produce a different route and will not reproduce this exact result.

Default replay: three laps. controller.yaml and parameters/recorded_effective_driver.yaml are authoritative; runtime/config preserves historical defaults, which are overridden.
