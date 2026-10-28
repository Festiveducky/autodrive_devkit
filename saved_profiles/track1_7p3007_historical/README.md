# track1_7p3007_historical

Recorded best: 7.3007 s. Track: track_1.

Use racing_gui.py Run saved, or bash replay.sh --laps 3 inside the container.
Reset Unity to the SAME track start, select Autonomous, then Connect.
controller.yaml contains the effective replay settings. No replanning occurs.

Historical observed time, not a newly validated replay on the current runtime.
Original map, path and controller configuration retained. Current compatibility runtime is frozen because the original executable source was not archived.
Historical fastest used evolving encoder calibration; the archived conversion is a retained calibration estimate, so exact time reproduction is not guaranteed.
Velocity envelope regenerated using the compatibility runtime; old runs did not include the newer steering-rate envelope.
