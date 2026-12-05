# Curve-exit speed fusion failure

Recording: `launcher_run-generated_20261101T023311_783202Z`.
This was an actual recorded collision, with the controller still reporting
`tracking`, not a predictive stop. The path and speed envelope are unchanged.

The map matcher continued producing fresh fits on the curves (approximately
0.008–0.020 m residuals with nearly full overlap). Residuals are fit diagnostics,
not proof that absolute pose error is that small. The clearest control error
was longitudinal velocity: around 27.57 s, evaluation ground speed was 6.62 m/s,
while the EKF/controller estimate remained near 2.7 m/s. The controller therefore
continued adding throttle despite the car already exceeding the upcoming target.

At frontend time 27.1583 s, calibrated encoders averaged 4.7496 m/s and scan motion
averaged 4.5408 m/s over the same 100 ms interval. Yet the longitudinal observer
was unavailable and reported that wheels disagreed with its inertial prediction.
The scan's condition number was 298.9, so its speed update was also discarded.
Yaw rate was around 0.79 rad/s, excluding the straight-only wheel recovery.

The old observer held speed rather than integrating longitudinal acceleration
when yaw rate exceeded 0.35 rad/s. It also rejected an independently agreeing
wheel/scan pair if the pair disagreed with that held prediction. The EKF kept
publishing predictions after its corrected-speed input expired; fresh EKF output
timestamps did not mean fresh longitudinal measurements. Map position and speed
were therefore able to disagree substantially despite abundant sensor returns.

## Fix

- Integrate longitudinal IMU acceleration through turns, including an 8 cm
  longitudinal sensor-lever-arm approximation. The existing short turning bridge
  still bounds unmeasured lateral-slip error; this is not an exact tire model.
- Permit a positive wheel/scan pair agreeing within 0.25 + 10% of speed to
  reanchor velocity immediately, even in a turn or with a poorly conditioned
  scan. They must describe the same physical 100 ms window. A weak scan alone
  remains insufficient, and zero/locked wheels do not corroborate ground speed.
- Record whether the EKF is predicting without recent speed measurements, and
  buffer the causal IMU/wheel/scan observer inputs in `odometry/motion_inputs_*.jsonl`
  for replay. These logs contain no simulator ground truth.

Regression checks include the recorded sensor-agreement values, turning
acceleration, locked-wheel zero rejection, both existing 3/4 m/s braking traces,
and frontend/ROS integration. The full high-speed recording does not contain raw
IMU inputs, so this is not a full causal replay of the revised car run.
No simulator driving was performed by the agent; closed-loop success still
requires the user-operated test.

Use the same `track3_fullspeed_physics_20261101` candidate with **Trust planned
speed profile** checked. Existing completion-mode behavior stays enabled, and
no predictive-stop restrictions were restored.
