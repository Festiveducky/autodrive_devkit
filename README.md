# AutoDRIVE Devkit

> **My fastest lap: 13.3s**

## [▶ Watch the Demo on YouTube](https://youtu.be/wSOCw4L_oYo)

[![Watch the AutoDRIVE Devkit demo on YouTube](https://img.youtube.com/vi/wSOCw4L_oYo/hqdefault.jpg)](https://youtu.be/wSOCw4L_oYo)

<p align="justify">
This directory hosts ROS 2 API (a meta-package), which supports modular algorithm development targetted towards autonomous driving. It uses client libraries for Python and C++, and can be therefore exploited by the users to develop their algorithms flexibly.
</p>

## Racing launcher

```powershell
python autodrive_devkit/racing_gui.py
```

Run from the repository root. A few Tkinter buttons handle Docker, ROS sourcing,
bridge setup, fresh mapping/planning/racing, or saved-profile replay. Three racing
laps by default; faster clean bests are archived after a completed fresh run.
The **13.2597 s** record and both previous-track records are in `saved_profiles/`.
See [SIMULATOR_RUNBOOK.md](SIMULATOR_RUNBOOK.md) for track selection, Unity
Reset/Autonomous/Connect, console commands and replay limitations.

For the detailed, beginner-accessible mathematical explanation of the **12.1423 s**
track-2 lap, see [How the core racing algorithm works](CORE_ALGORITHM_12_1423S.md).
It traces the frozen SLAM/map provenance, minimum-time generation, pure-pursuit
and PI controllers, validation, timing checks, optimizations, and alternate modes.

For the experimental periodic nonlinear path/speed optimizer, track_3 crash
audit, and the remaining gap to the 11 s reference, see
[Nonlinear lap planning](NONLINEAR_LAP.md).

The **Calibrate 3 m/s** and **Calibrate 4 m/s** buttons each run one bounded straight-line pulse
and records the coast automatically. See [Calibration steps](CALIBRATION.md)
before the first user-operated test; no simulator Data Recorder is required.

For the recorded braking-velocity fix and new track_3 candidates, see
[Track 3 calibrated candidate](TRACK3_CALIBRATED_20261031.md).

## SETUP

1. Clone the `AutoDRIVE-RoboRacer-Sim-Racing` repository.
    ```bash
    $ git clone https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing.git
    ```
2. Give executable permissions to the Python scripts.
   ```bash
   $ cd autodrive_devkit
   $ sudo chmod +x *.py
   ```
4. Install the necessary dependencies as mentioned below.
    [AutoDRIVE Devkit's ROS 2 API](https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing/tree/main/autodrive_devkit) has the following dependencies (tested with Python 3.8, 3.9 and 3.10):
    
    - Websocket-related dependencies for communication bridge between [AutoDRIVE Simulator](https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing/tree/main/autodrive_simulator) and [AutoDRIVE Devkit](https://github.com/AutoDRIVE-Ecosystem/AutoDRIVE-RoboRacer-Sim-Racing/tree/main/autodrive_devkit) (version sensitive):
    
      | Package            | Python 3.8 | Python 3.9 | Python 3.10 |
      |--------------------|------------|------------|-------------|
      | eventlet           | 0.33.3     | 0.33.3     | 0.33.3      |
      | Flask              | 1.1.1      | 1.1.1      | 1.1.1       |
      | Flask-SocketIO     | 4.1.0      | 4.1.0      | 4.1.0       |
      | python-socketio    | 4.2.0      | 4.2.0      | 4.2.0       |
      | python-engineio    | 3.13.0     | 3.13.0     | 3.13.0      |
      | greenlet           | 1.0.0      | 1.0.0      | 1.1.0       |
      | gevent             | 21.1.2     | 21.1.2     | 21.12.0     |
      | gevent-websocket   | 0.10.1     | 0.10.1     | 0.10.1      |
      | Jinja2             | 3.0.3      | 3.0.3      | 3.0.3       |
      | itsdangerous       | 2.0.1      | 2.0.1      | 2.0.1       |
      | werkzeug           | 2.0.3      | 2.0.3      | 2.0.3       |
    
    - Generic dependencies for data processing and visualization (usually any version will do the job):
    
      | Package               | Tested Version |
      |-----------------------|----------------|
      | attrdict              | 2.0.1          |
      | numpy                 | 1.22.2         |
      | pillow                | 9.0.1          |
      | opencv-contrib-python | 4.10.0.84      |
      | transforms3d          | 0.4.2          |
  
    - Install dependencies using `requirements.txt` file (use the file specific to your Python version &#8594; check using `python3 --version`):

      ```bash
      $ pip3 install -r requirements_python_3.8.txt # Python 3.8
      $ pip3 install -r requirements_python_3.9.txt # Python 3.9
      $ pip3 install -r requirements_python_3.10.txt # Python 3.10
      ```

    - ROS 2 dependencies for data processing and visualization (usually any version will do the job):

      ```bash
      $ sudo apt install ros-$ROS_DISTRO-tf-transformations
      $ sudo apt install ros-$ROS_DISTRO-imu-tools
      ```

## USAGE

- **Bringup:**
    - **Headless Mode Bringup:**
      ```bash
      $ ros2 launch autodrive_roboracer bringup_headless.launch.py
      ```
      **[OR]**
    - **Graphics Mode Bringup:**
      ```bash
      $ ros2 launch autodrive_roboracer bringup_graphics.launch.py
      ```

- **Teleoperation:**
  ```bash
  $ ros2 run autodrive_roboracer teleop_keyboard
  ```

## Incremental racing development

See [RACING_PROGRESS.md](RACING_PROGRESS.md) for feature status, acceptance criteria,
and conceptual/math explanations. Follow [SIMULATOR_RUNBOOK.md](SIMULATOR_RUNBOOK.md)
for the Windows simulator, Docker bridge, manual Connect step, and passive diagnostics.

For the integrated slow mapping/localization stack (Features 3-5), build and source the
updated package, then run this **instead of a separate bridge/controller**:

```bash
ros2 launch autodrive_roboracer mapping.launch.py
# After Unity Reset -> Autonomous -> Connect and healthy stationary mapping:
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: true}'
# Request a coasting stop:
ros2 service call /mapping_controller/enable std_srvs/srv/SetBool '{data: false}'
```

Tune measured-speed settings in `config/mapping_controller.yaml`; the old open-loop
driver is archived as `legacy_gap_node`. The runbook covers graph saving, fresh-session
localization, bounded tests, and required Humble TF library updates.

For Features 6-7, generate the corridor and minimum-curvature geometry offline:

```bash
ros2 run autodrive_roboracer plan_track --map /path/to/saved_map.yaml \
  --config /home/autodrive_devkit/src/autodrive_devkit/config/track_planning.yaml \
  --output /path/to/new_output_directory
```

Use `--corridor-only` to test Feature 6 separately. Outputs include corridor/route images,
curvature comparison, validated periodic geometry and CSV, and a detailed safety report.
This command sends no driving commands; the gap follower remains the mapping fallback.
See the progress document for the generated map overlays and validation results.

For saved-line tracking, `nmpc.launch.py` selects one saved-map localization stack and
one exclusive real-time NMPC driver. It loads `path.npz` once; it does not recompute the
geometric route while driving. Online control uses nonlinear bicycle prediction and
one condensed OSQP update, with nonlinear footprint/grip validation and a command watchdog.
It starts disabled. See [SIMULATOR_RUNBOOK.md](SIMULATOR_RUNBOOK.md) for exact launch,
enable/stop, recording and image commands, and [RACING_PROGRESS.md](RACING_PROGRESS.md)
for model equations, timing evidence, calibration limits and remaining acceptance gates.
