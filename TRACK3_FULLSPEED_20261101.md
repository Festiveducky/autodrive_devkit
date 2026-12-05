# Track 3 full-speed experiment

Latest controller update: [smooth turn control](TURN_CONTROL_20261101.md).
The path, speed profile and straight-speed limits are unchanged; the selected
candidate now uses acceleration feedforward and tighter corner feedback.

Select `track3_fullspeed_physics_20261101` under saved map
`launcher_map_20261031T163236_351250Z_e1d4db3867f74d08`.
This is a separate experimental generated candidate, not a verified lap record.

Final offline estimate: **10.2238 s**, peak planned speed **10.0078 m/s**,
length **57.0738 m**. The 12 m/s software bound is not active in this envelope.
Independent footprint validation and periodic envelope preflight passed;
24 generated-replay tests passed, including roundoff acceptance and rejection
of changed or non-finite envelopes. No actual 11 s result is claimed.

1. Stop any old session, reopen the updated GUI, and select track_3 and this map.
2. Select the new generated candidate. Check **Trust planned speed profile** and
   leave **Enable LiDAR obstacle guard** checked. Those two GUI checkboxes override
   the candidate's recorded runtime options; other generation sliders do not
   replace its stored limits during replay.
3. Reset Unity to the original map start, select Autonomous, choose three laps,
   click **Run generated path**, and Connect as usual.

The 5 m/s verification limit is removed. The existing 12 m/s software bound
remains, together with position, localization, obstacle and clearance supervision.
The optimized envelope still slows for corners and braking; constant full throttle
would not minimize time around this circuit.

The target is an approximately 11 s **measured** lap. The artifact's `report.json`
contains its separately labeled offline model estimate. No fixed conversion
from model time to simulator lap time is established, especially after changing
speed-control mode. No simulator driving was performed by the agent.

Changes from the earlier uncapped experimental profile:

| Parameter | Previous | New |
| --- | --- | --- |
| Straight / turn speed bound | 12 / 12 m/s | 12 / 12 m/s |
| Cornering acceleration | 6.4 m/s² | 8.0 m/s² |
| Steering rate | 1.15 rad/s | 1.5 rad/s |
| Planned acceleration / coast | 3.5 / 4.5 m/s² | unchanged |
| Throttle rise rate | 0.1/s | 0.2/s, as used in calibration |
| Trust planned speed profile | false | true |
| Main mass parameter | 3.5 kg | 3.47 kg serialized sprung-body mass |

The optimizer searches the periodic line and speed, including rolling lap seams,
then independently validates the retained line and executable envelope. Wall
safety and localization margins are unchanged. The baseline and saved lap
archives are preserved.

Imported geometry and serialized physics are recorded in `physics_provenance.json`
inside the candidate. The 8 m/s² cornering and 1.5 rad/s steering limits are
experimental assumptions, not identified limits from those assets. Mass does not
affect the kinematic path optimization. Tire curves were recovered, but the model
still approximates grip with a friction circle; motor/brake mapping and runtime
overrides were not recovered. See [the physics inspection](UNITY_PHYSICS_20261031.md).

The linked YouTube run was used as the 11 s benchmark. Its racing line and braking
points have not been visually analyzed, so this candidate is not video-guided.

The latest existing 5 m/s attempt (`launcher_run-generated_20261031T190232_368099Z`)
ended with a tracking/clearance fault and a collision after two lap crossings.
The new profile is an explicitly requested performance experiment; successful
closed-loop tracking at its higher speeds has not been demonstrated.

Generation is reproducible with
`diagnostics/generate_track3_fullspeed_20261101.py` from the devkit directory.
The script performs offline planning and replay-command validation only.
Generated profile loading allows 1e-10 absolute numerical roundoff for Windows
planning versus Linux replay; materially changed envelopes are still rejected.
Frozen saved-profile validation is unchanged.
