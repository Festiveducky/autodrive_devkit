# Failed run - DEBUG ONLY - DO NOT REUSE FOR RACING

User reported this generated lap was a complete failure and explicitly requested preserving it for debugging, making a note for later, then pausing.

Source: diagnostics/launcher_map_20261028T034426_332728Z
Track label: track_2. Generator: original (confirmed by session log).
Outcome: racing started at full profile pace 6.350523697806442 m/s, then stopped for collision detected; session disarmed. Do not promote this route to saved_profiles or use it as a performance baseline.

Handoff preceding failure: first new lap crossing completed mapping; positioning moved 1.304 m; stopped footprint clearance 0.2251 m exceeded required 0.1950 m. Planning and localization proceeded. Racing began at wall_time 1793159497.3763447; collision stop at 1793159503.031599. This records observations only, not a root-cause diagnosis.

The verified ZIP preserves the entire run, including map/posegraph/data, generated minimum-curvature and racing routes, speed profiles, planning reports, localization and control recordings, session/evaluation logs, effective parameters, plus an installed runtime snapshot and current checkout source/configuration/launcher. Installed runtime was captured after the failed run; retain effective run parameter files as authoritative. No replay launcher is provided and this archive is outside the selectable saved-profile library.

Next time: inspect the first collision and preceding localization/control telemetry against the generated route before changing behavior. Further debugging, code changes, and simulator trials are PAUSED at the user's request.
