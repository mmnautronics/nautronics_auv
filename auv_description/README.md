# AUV Description (auv_description)

Simulation and description package for the AUV: the `prototype_vehicle` robot
model, competition course models, and the Gazebo (`gz-sim`) worlds it's
spawned into.

## Contents

- **`models/prototype_vehicle/`**: the vehicle itself, built from the 2026
  CAD (`Araç 2026.STEP`) by `scripts/vehicle_model/generate_vehicle_model.py`.
  - `prototype.urdf.xacro`: top-level robot description. Mass, inertia,
    added mass, damping, collision/buoyancy shapes and thruster poses all
    come from `config/vehicle_2026.yaml`; nothing physical is typed in by
    hand. Arguments: `thruster_model` (`t200`, default, or `gz`) and
    `battery_voltage` (V, default 16).
  - `config/vehicle_2026.yaml`: GENERATED physical model (see
    `scripts/vehicle_model/README.md` for the assumptions behind it).
  - `config/t200_performance.yaml`: Blue Robotics' measured T200 table
    (thrust, rpm, current against PWM at 10–20 V), from
    `scripts/vehicle_model/t200_table.py`.
  - `meshes/vehicle_2026.glb`: the coloured visual mesh (PBR glTF,
    translucent acrylic hull); `meshes/torpedo_dart.glb`: the dart.
  - `macros/`: one xacro macro per part — `thruster_macro` (T200Thruster
    plugin, or the stock gz Thruster with `thruster_model:=gz`),
    `plugins.xacro` (Hydrodynamics, ArduPilotPlugin, joint state, odometry),
    `imu_macro`, `camera_macro`, `dvl_macro` (Water Linked DVL-A50),
    `ping1d_macro` (Blue Robotics Ping1D echosounder, imitated with a narrow
    gpu_lidar — see the comment in that file), `torpedo.xacro`.
- **`src/T200Thruster.cc`**: gz-sim system plugin for a Blue Robotics T200
  driven by the PWM pulse ArduSub sends: interpolates the measured table at
  the battery voltage (dead band, forward/reverse asymmetry included), adds a
  first-order spin-up lag, thrust loss with inflow speed and the propeller's
  reaction torque, and publishes `/model/prototype_vehicle/thrusterN/thrust`
  and `.../current`. Built only when `gz-sim8` development files are found
  (otherwise use `thruster_model:=gz`).
- **`scripts/urdf_to_sdf.py`**: xacro → SDF for spawning (keeps
  `<fluid_added_mass>` in the inertial block and sets collision bitmasks).
- **`models/water_surface*/`**: visual-only translucent water surface
  (the physics surface is the Buoyancy system's graded density at z = 0).
- **`models/`**: course/prop models spawned into the worlds (`pool`,
  `teknofest_pipe`, `robosub_*`, `bluerov2_heavy`, `sand_heightmap`, ...).
  Each is a standalone `model.sdf` + `model.config`, includable with
  `<include><uri>model://&lt;name&gt;</uri></include>`.
- **`worlds/`**: `robosub_2026.world` (default, RoboSub 2026 course), `teknofest_pool.world` and `open_water.world`.
  Course fixtures (lane markers, waypoint markers, pipe) live inline in the
  world file; reusable static geometry (the pool itself) is a `models/`
  entry included by the world instead of being duplicated inline.
- **`launch/gazebo.launch.py`**: spawns `gz-sim` with the selected world,
  bridges Gazebo <-> ROS topics via `config/bridge.yaml`, and spawns the
  vehicle (plus the two torpedo props).

## Usage

```bash
ros2 launch auv_description gazebo.launch.py
# or a specific world:
ros2 launch auv_description gazebo.launch.py world:=open_water.world
# headless (no GUI), linear thruster model, a nearly flat battery:
ros2 launch auv_description gazebo.launch.py gui:=false thruster_model:=gz battery_voltage:=14.0
```

The battery voltage can also be changed while running (T200 mode):
`gz topic -t /model/prototype_vehicle/battery_voltage -m gz.msgs.Double -p 'data: 14.8'`.

To check the vehicle's dynamics headless (buoyancy, trim, top speed,
coast-down, heading stability, yaw rate, ESC dead band), after building:

```bash
python3 scripts/vehicle_model/check_dynamics.py
```

## Changing the vehicle

Change the CAD or the constants in
`scripts/vehicle_model/generate_vehicle_model.py` (masses, drag
coefficients, trim ...) and regenerate — see
`scripts/vehicle_model/README.md`. Do not edit `config/vehicle_2026.yaml` by
hand.

## Adding a part/sensor

1. Add `models/prototype_vehicle/macros/<part>_macro.xacro` with an
   `xacro:macro` that emits the link/joint (and a `<gazebo>` sensor block if
   it's a sensor).
2. `xacro:include` it and call the macro from `prototype.urdf.xacro`.
3. If it publishes a Gazebo topic ROS needs, add the mapping to
   `config/bridge.yaml` (or, for message types `ros_gz_bridge` doesn't
   support out of the box — see the DVL — a small dedicated bridge node
   under `auv_hardware`).
