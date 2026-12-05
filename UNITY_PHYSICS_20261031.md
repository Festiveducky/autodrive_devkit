# Unity physics inspection and 5 m/s failure

Read-only inspection on 2026-10-31; no simulator driving was performed.

The linked [repository](https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing/tree/fde15908fcf41f23d0e7519d1682f4a04b5f73cf)
ships a compiled simulator. Its recursive tree contains no C# scripts, Unity
scenes, prefabs or source `.asset` files. Serialized build data is readable,
but that does not recover all runtime actuator logic.

`scripts/inspect_unity_vehicle.py` was used with isolated optional UnityPy
tooling to read `Data/level0` and `Data/globalgamemanagers` from both the local
Linux build and the downloaded Windows practice build. Their extracted wheel,
rigid-body, physics and time settings agree. Reports, original copied small
assets and hashes are in `diagnostics/physics_inspection_20261031/`.

| Serialized setting | Value |
| --- | --- |
| Wheel radius | 0.059 m |
| Main Rigidbody mass | 3.470 kg |
| WheelCollider mass, each of four | 0.109 kg |
| Main Rigidbody drag / angular drag | 0.273 / 0.100 |
| Suspension spring / damper | 500 N/m / 100 N s/m |
| Suspension travel / target | 0.05 m / 0.5 |
| Wheel damping rate | 0.25 |
| Forward curve extremum (slip, value) | (0.15, 0.90) |
| Forward curve asymptote (slip, value) | (0.25, 0.58) |
| Forward stiffness | 0.8 |
| Sideways extremum / asymptote | (0.01, 1.0) / (0.10, 0.5) |
| Sideways stiffness | 1.0 |
| Fixed timestep | 0.001 s |
| Maximum allowed timestep | 0.100 s |
| Gravity magnitude | 9.81 m/s² |

These are serialized settings, subject to runtime overrides. Automatic center
of mass and inertia are enabled: the stored zero COM and unit inertia tensor
are not measured physical values. The fixed timestep is not the bridge delivery
interval or controller period.

Unity uses [slip-based wheel friction](https://docs.unity3d.com/2023.2/Documentation/Manual/wheel-colliders-friction.html),
with separate longitudinal and lateral curves. These curve values must not
simply be substituted for the planner's friction coefficient. Wheel rotation
does not establish ground speed under braking/slip. The
[official vehicle guide](https://autodrive-ecosystem.github.io/competitions/roboracer-sim-racing-guide-2024/)
also describes suspension, tire slip and actuator dynamics; its older example
is supporting documentation, not proof of runtime settings in this build.

The exact throttle-to-motor/brake torque function, runtime steering filtering,
runtime COM/inertia overrides and combined-slip behavior have not been recovered.
MonoBehaviour decoding did not expose the relevant control fields. Thus we
cannot yet replace measured acceleration/coast calibration with an exact
simulator model. Existing approximately 6 m/s² coast measurements up to 4.4 m/s
remain evidence; they do not establish braking at 9–10 m/s or cornering limits.

## Latest user-operated run

`launcher_run-generated_20261031T185012_783677Z` reached two lap crossings with
zero recorded collisions, then stopped progressing at about 193 s simulator time.
Before the failure, recorded tracking RMS was approximately 0.031 m. During a
braking turn the observer held approximately 4.12 m/s while evaluation-only
ground speed fell through 1.86 and 0.72 m/s to zero. Full-geometry scan matches
remained accepted. The observer subsequently rejected both lower wheel and scan
velocities and expired indefinitely (`bounded longitudinal velocity unavailable`).
This identifies an observer lockout; it does not establish full-speed pursuit
or PI performance, or explain every observed driving imperfection.

The fix retains the short turning prediction window, and allows three consecutive
full-geometry accepted scan speeds, consistent with a bounded acceleration, to
reanchor a stale/inconsistent prediction. Turning scan updates no longer carry
the old speed forward with a low correction gain. Raw zero wheel speed alone
still cannot reset the estimate. No tracking, clearance or scan-matching gates
were relaxed. Regressions cover braking turns, recovery from expiry, isolated
false-zero scans and inconsistent scan jumps, alongside both recorded straight
calibration traces. A live run is still required to validate closed-loop behavior.

Next user test: stop the old session, reopen the GUI so its next run builds the
updated code, reset to the saved map's original start, select Autonomous,
and run `track3_velocity_check_5mps_20261031` for three laps, using Connect
as usual. No additional calibration is requested for this specific failure.
Keep the experimental 9–10 m/s candidate untested for now.
