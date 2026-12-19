# Nautronics AUV

**Nautronics AUV** is a ROS 2 based Autonomous Underwater Vehicle project. This repository contains the source code for simulation, control, vision, and hardware integration.

## Table of Contents
- [Requirements](#requirements)
- [Installation](#installation)
- [Usage](#usage)
- [Packages](#packages)
- [Credits](#credits)

## Requirements

- **ROS 2** (Humble Hawksbill recommended)
- **ArduPilot**
  - [https://github.com/ArduPilot/ardupilot](https://github.com/ArduPilot/ardupilot)
- **ArduPilot Gazebo**  
  - [https://github.com/ArduPilot/ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo)
- **Gazebo Sim (Harmonic for ROS 2)**  
  - [https://gazebosim.org/docs/latest/getstarted/](https://gazebosim.org/docs/latest/getstarted/)

## Installation

Follow these steps to set up the development environment:

1. **Create a Workspace**
   ```bash
   mkdir -p ~/nautronics_ws/src
   cd ~/nautronics_ws/src
   ```

2. **Clone the Repository**
   ```bash
   git clone https://github.com/yusufeskin/nautronics_auv
   cd ~/nautronics_ws
   ```

3. **Import Dependencies**
   ```bash
   vcs import src < src/nautronics_auv/nautronics.repos
   ```

4. **Install Python Requirements**

   Only what rosdep cannot install on Ubuntu 22.04 (currently PyQt6):
   ```bash
   pip3 install -r src/nautronics_auv/requirements.txt
   ```

5. **Install ROS Dependencies**

   Every package declares what it uses in its `package.xml`, so rosdep installs
   the rest (including pip packages such as pymavlink and ultralytics):
   ```bash
   sudo apt update
   rosdep update
   rosdep install --from-paths src --ignore-src -y --skip-keys python3-pyqt6
   ```

   For simulation, install the ROS ↔ Gazebo **Harmonic** bridge from the OSRF
   repository instead of the `ros-humble-ros-gz` packages (those are built for
   Gazebo Fortress):
   ```bash
   sudo apt install ros-humble-ros-gzharmonic
   ```

6. **Build the Workspace**
   ```bash
   colcon build --symlink-install
   ```

7. **Source the Workspace**
   ```bash
   source install/setup.bash
   ```

### GZ Sim & ArduPilot Configuration

Add the ArduPilot Gazebo model paths to your `~/.bashrc`:

```bash
echo 'export GZ_SIM_RESOURCE_PATH=$HOME/ardupilot_gazebo/models:$HOME/ardupilot_gazebo/worlds:${GZ_SIM_RESOURCE_PATH}' >> ~/.bashrc
source ~/.bashrc
```

The `auv_description` models are added to `GZ_SIM_RESOURCE_PATH` automatically by its environment hook when you run `source install/setup.bash`.

## Development & CI

Every pull request runs [`.github/workflows/ci.yml`](.github/workflows/ci.yml):

| Job | What it checks | Time |
|---|---|---|
| Lint (pre-commit) | YAML/XML syntax, large files, [ruff](ruff.toml) bug checks (undefined names, unused imports/variables) | seconds |
| Lint workflows | `actionlint` on the GitHub workflows | seconds |
| Entry points & launch files | every `console_scripts` module exists, every launch file only starts executables that exist ([`tools/ci/check_ros_entrypoints.py`](tools/ci/check_ros_entrypoints.py)) | seconds |
| Unit tests (no ROS) | pure-logic pytest tests in `auv_control/test`, `auv_vision/test` and `auv_c2/test` | seconds |
| C2 extension | `npm ci`, typecheck, tests and `.foxe` package of [`auv_c2/foxglove_extension`](auv_c2/foxglove_extension/README.md) (artifact `nautronics-c2-foxe`) | ~1 min |
| ROS humble build & test | `rosdep` + `colcon build`, imports every node module, `colcon test` | minutes |

Run the same checks locally before pushing:

```bash
pip install pre-commit pytest numpy
pre-commit install            # now runs on every git commit
pre-commit run --all-files
python -m pytest auv_control/test auv_vision/test auv_c2/test
```

Known broken launch references are listed in
[`tools/ci/known_issues.txt`](tools/ci/known_issues.txt); delete a line when you
fix it (CI fails if a listed issue no longer happens).

New logic should go in a ROS-free module (see `auv_control/auv_control/mixer_math.py`)
with a test next to it in `<package>/test/`.

## Packages

This repository consists of several ROS 2 packages:

- **[auv_bt](auv_bt/README.md)**: Behavior Tree implementations for mission planning.
- **[auv_c2](auv_c2/README.md)**: Command & control (Komuta Kontrol, TEKNOFEST İleri Kategori): vehicle-side `c2_bridge` node and Foxglove/Lichtblick panels (map, ruler, waypoints, Start/Abort, telemetry, detection, event log).
- **[auv_cam](auv_cam/README.md)**: Camera handling and image collection nodes.
- **[auv_control](auv_control/README.md)**: Control algorithms, including thruster mixing and visual servoing.
- **[auv_description](auv_description/README.md)**: URDF/Xacro descriptions and simulation models.
- **[auv_hardware](auv_hardware/README.md)**: Hardware interfaces for sensors and actuators.
- **[auv_interfaces](auv_interfaces/README.md)**: Custom ROS 2 messages and service definitions.
- **[auv_vision](auv_vision/README.md)**: Computer vision algorithms (Object detection, Keypoint detection).
- **additional_drivers**: External drivers imported via `nautronics.repos` ([gscam2](https://github.com/clydemcqueen/gscam2) camera driver, [waterlinked_dvl](https://github.com/yusufeskin/waterlinked_dvl) DVL driver).

## Credits

The RoboSub task models and the course layout in the simulation are **not
ours** - they are the [ITU AUV Team](https://github.com/itu-auv/auv-software)'s
work, redistributed here under their BSD 3-Clause licence with our thanks.
That covers the gate, slalom, path markers, bins, torpedo board, octagon and
the Task 5 pickup objects in `auv_description/models/`, and the layout in
`auv_description/worlds/robosub_2026.world`. We adapted them to run under
Gazebo Sim; those changes are listed in
[`auv_description/models/ITU_AUV_NOTICE`](auv_description/models/ITU_AUV_NOTICE).

The pool textures come from
[HonuRobotics/bluerobotics_models](https://github.com/HonuRobotics/bluerobotics_models)
(Apache-2.0).

See [NOTICE](NOTICE) for the full list of third-party assets and their
licences.
