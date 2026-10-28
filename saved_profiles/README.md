# Saved racing profiles

Open `../racing_gui.py` to select a record. Three laps by default.

- `13p26s_20261027`: bridge track (`track_2`), 13.2596998215 s; executed runtime and effective settings.
- `track1_7p3007_historical`: previous short track (`track_1`), historical fastest 7.3007001877 s.
- `track1_7p4266_stable`: previous track, later stable 7.4266 s run.

Each archive has map/image, curve, velocity envelope, controller/frontend parameters,
evidence, frozen runtime and checksums. `replay.sh` sources ROS and pins that runtime.
Match Unity's track and original reset start. Historical short-track records use a
current compatibility runtime; their README/manifest explains reproduction limits.

Fresh completed runs save faster clean records automatically for the selected track,
preserving all earlier records. Use a unique track name when switching circuits.
Hidden `.staging_*` directories are incomplete and never listed as runnable entries.
