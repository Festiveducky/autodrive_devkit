# Third-turn stop: accepted motion was being discarded

Recording: `launcher_run-generated_20261101T024247_768054Z`.
The controller remained enabled and reported `tracking` throughout the stop.
No predictive-stop fault caused it. It held zero throttle because its EKF speed
prediction stayed above the planned target after actual motion had stopped.

The speed observer accepted its last input near 25.2353 s. During braking, accepted
scan fits had condition numbers around 50.2–72.8, just above the observer's separate
cutoff of 50. Wheel encoders approached zero before the body stopped, so they did
not independently replace those missing ground-speed updates. After the turning
bridge expired, the observer stopped publishing. One IMU sample at 25.818 s was
also rejected as an acceleration outlier. Subsequent scan speeds converged to
zero, with condition about 61, but the same cutoff prevented recovery indefinitely.

The local EKF continued publishing predictions. That is not evidence of current
velocity measurements: at 50.1566 s, its last corrected-speed input was 24.9213 s
old. Estimated speed was 7.35 m/s despite the stationary car. With predictive stops
removed as requested, the controller continued dead reckoning and reporting
tracking; its position error eventually became enormous.

## Correction

Condition number now controls a continuous scan update weight,
`min(1, 50 / condition)`, instead of rejecting accepted motion at 50. A condition
of 51 gives almost the same influence as 50. Positive encoder/LiDAR agreement
still overrides a stale prediction. Weak isolated scan motion cannot force a
large reinitialization without stronger evidence. Finite-input/timestamp checks
and rejection of contradictory wheel-lock zeros remain; these address observed
failure modes rather than predicting a collision.

The buffered inputs made a causal replay possible this time. The regression
fixture `test/fixtures/curve_braking_20261101.json.gz` contains 1,336 observer input
events from this run, plus separately held-out evaluation samples. Replay of the
fixed observer recovers after the IMU spike, finishes at zero speed, and stays
below 0.016 m/s after time 26 s. Moving-braking RMS error against the held-out
evaluation snapshots is about 0.313 m/s. Only one IMU-step estimate is unavailable
in the checked braking/stop interval, rather than an indefinite input outage.
The test does not use ground truth to update the observer.

The stationary launcher session was stopped to rebuild. No actual simulator
driving was performed by the agent. The path, speed profile and completion-mode
policy are unchanged; the next user run uses the same candidate.
