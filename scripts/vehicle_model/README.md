# Vehicle model generator

Scripts that turn the vehicle's CAD and Blue Robotics' thruster data into the
simulation model in `auv_description/models/prototype_vehicle/`. They are
not part of the ROS build; run them only when the CAD or an assumption below
changes, and commit what they write.

| Script | Writes |
| --- | --- |
| `generate_vehicle_model.py` | `meshes/vehicle_2026.glb`, `meshes/torpedo_dart.glb`, `config/vehicle_2026.yaml` |
| `w30_table.py` | `config/w30_performance.yaml` (the vehicle's CubeMars W30s) |
| `t200_table.py` | `config/t200_performance.yaml` (Blue Robotics T200, optional) |
| `check_dynamics.py` | nothing: runs the built model headless and checks how it behaves |

## Regenerating

```bash
pip install cadquery-ocp trimesh fast-simplification numpy scipy openpyxl

# from the STEP (about 2 minutes; the tessellation is cached in ~/.cache)
python3 generate_vehicle_model.py "/path/to/Araç 2026.STEP"
# after changing only constants, reuse the cache (add --no-visual to keep the mesh)
python3 generate_vehicle_model.py

# W30 table: the numbers are typed in from CubeMars' W30 test charts
# (thrust, rpm, current vs. PWM at 16/19/24 V) inside the script
python3 w30_table.py
# T200 table, from
# https://cad.bluerobotics.com/T200-Public-Performance-Data-10-20V-September-2019.xlsx
python3 t200_table.py T200-Public-Performance-Data-10-20V-September-2019.xlsx

# then rebuild and check
colcon build --packages-select auv_description
python3 check_dynamics.py            # --thruster-model gz, --voltage 14 ...
```

`check_dynamics.py` needs the workspace sourced (Gazebo Harmonic Python
bindings). It checks:
- the vehicle stays level and rises slowly at rest;
- it floats with its top out of the water;
- top speed and acceleration;
- coast-down;
- open-loop heading at full speed;
- yaw rate;
- the ESC dead band.

## How the model is built

**Geometry.** The STEP is one SolidWorks body made of ~235 shells with
per-face colours. Frame: STEP +Z forward, +Y up, +X left, in mm. base_link
is x forward, y left, z up, in m, with its origin at the centre of the
pressure hull. Shells are classified:
- hull tube: the largest closed shell;
- end caps: square flanges and the front window;
- the 8 thrusters (CubeMars W30, Ø100 × 107 mm);
- the two torpedo darts;
- other parts.

**Visual.** Faces are grouped by CAD colour, decimated to about 220k
triangles and written as one PBR glTF. The hull and the front window are
translucent acrylic. The CAD is mostly black (frame) and dark grey (thrusters),
and the mesh keeps those colours.

**Buoyancy.** Each closed shell's volume comes from the mesh (11.53 L
total). The collision shapes match those volumes and, with the world's
graded Buoyancy system, give buoyancy and a waterline:
- the hull is 6 horizontal slabs whose widths match the circle at each
  height;
- the end caps are boxes;
- the thrusters are cylinders (vertical) or spheres (horizontal);
- other parts are boxes thinned to their real volume.

No shape is rotated: gz-sim 8's graded buoyancy ignores a collision's
orientation when it cuts it at the surface. This is a gz bug, and it made
the vehicle stall under the surface.

**Mass and trim (assumptions; weigh the vehicle and update these).**
- Mass = ρ·V − `NET_BUOYANCY_KG` (0.20 kg positive buoyancy). The vehicle
  rises at about 7 cm/s.
- The CAD parts get material densities from their colour (`MATERIALS`:
  frame POM, acrylic, aluminium, printed plastic, ...).
- Each W30 is 420 g in air, 200 g in water (from the thruster block of
  `w30_performance.yaml`); the DVL is 200 g.
- What the CAD does not show is filled in as the team builds and trims the
  real vehicle:
  - the battery, 1.2 kg, in the middle of the tube;
  - the electronics, an estimated 0.6 kg, in the tube;
  - the rest (0.49 kg) is lead added by hand on the bottom of the frame,
    placed so the vehicle sits level.
- The frame ends before the point that would level the vehicle, so the lead
  goes to the frame's front end and the battery slides 5.7 cm forward. This
  gives a mass of 11.33 kg and BG = 16.6 mm.
- **All of the mass/trim numbers are estimates**: the real mass, ballast
  and BG should be measured and put here.

**Added mass** (6×6 about the origin, set as `<fluid_added_mass>` so DART
integrates it implicitly):
- Hull: per slice, as a slender body with the same L/D (axial 0.14,
  transverse 0.80).
- Thruster nozzles: water inside the duct moves with it.
- Every other part: DNV-RP-C205 rectangular-plate coefficients in each
  direction, reduced for perforation by the DNV-RP-H103 (§4.6.4.1) curve
  (A/A₀ = 0.7 + 0.3·cos(π(P−5)/34) for 5 < P < 34 %, exp((10−P)/28) above).
  Water flows through holes, so a 42 % open side plate keeps only about a
  third of its solid added mass.
- Result: about [3.5, 13.8, 11.3] kg and [0.11, 0.15, 0.29] kg·m².

DART prints `Inertia::verifySpatialTensor mismatch ... invalid spatial
inertia tensor` at start-up. The added mass's translation–rotation block is
not skew-symmetric like a rigid body's. A diagonal-only test behaved the
same, so the full matrix is kept and the warning can be ignored.

**Damping** (gz Hydrodynamics plugin, Fossen form):
- **Quadratic drag:** ½ρ·Cd·A, with A projected from the CAD silhouette in
  each direction and Cd 0.9 / 1.1 / 1.1 (bluff open frame).
- **Rotational drag:** strip theory, part by part (∫ ½ρ·Cd·|r|³ dA), but
  at least what was identified on a BlueROV2 Heavy, a frame of the same size
  (1.55 N·m·s²/rad² quadratic, 0.07 N·m·s/rad linear; Wu 2018, von Benzon
  et al. 2022). Strip theory over the solid parts gives a third of that and
  left the vehicle rocking for a dozen periods after every push.
- **Where the drag acts.** gz's Hydrodynamics plugin applies its force at the
  link origin. Moment terms (`mWabsW`, `mUabsU`, `nVabsV`, ...) move each
  drag force onto the line of the thrusters that drive that axis: heave drag
  over the middle of the vertical thrusters (3 cm aft of the CoM), surge and
  sway drag at the horizontal thrusters' height (3 cm above it). This is a
  calibration to the real vehicle, which goes straight forward and up/down
  level in MANUAL. In steady motion thrust and drag are equal and opposite,
  so they only cancel on the same line. The silhouette centroids (printed by
  the script) are about 2 cm off that and tipped the vehicle over in a climb
  or at full surge; they weigh the open plates like solid ones.
- **Linear damping:** from a crossover speed of 0.2 m/s and 0.05 rad/s,
  where linear equals quadratic damping (as in measured BlueROV2 data).
- **Lift, the `damping_cross` terms (`yVabsU`, `nRabsU`, ...).** The added
  mass produces the Munk moment (Y_v̇ − X_u̇)·u·v, which turns a moving body
  broadside. On its own it made the vehicle spin at full speed and climb
  out of a dive. In potential flow the Munk moment is a couple: a force at
  each part's leading edge and an opposite one at its trailing edge. At a
  sharp or blunt trailing edge the flow separates and the rear force is not
  there (Kutta condition; Jones' slender-wing theory; Allen & Perkins for a
  blunt base).
- **Where the lift force goes.** Each thin plate gets
  F = −½ρ·S·CLα·|u|·w_local at its trailing edge (Helmbold lift slope),
  and so does the hull's flat rear end (−U·v·m′_base). These forces resist
  sideslip and damp turning in proportion to speed.
- **Result:** at full thrust (W30 at 22.2 V, 1.77 m/s) the vehicle holds
  its heading open loop within about 2° and pitches about 2°.
- **Limitation:** the base/trailing-edge position is taken for forward
  motion. Going backwards it is not swapped.

**Thrusters.**
- Poses and axes come from the CAD.
- They are numbered and signed like ArduSub's vectored-6DOF frame
  (BlueROV2 Heavy layout: 1 FR, 2 FL, 3 RR, 4 RL horizontal; 5–8 vertical).
  The script fails if the CAD axes do not line up with that frame.
- `TableThruster` (`auv_description/src`) uses the measured table at the
  battery voltage (default 22.2 V, 6S nominal), with the constants from the
  table's `thruster` block. For the W30:
  - a 0.1 s spin-up lag;
  - thrust loss with advance ratio (zero thrust at J = 1.1, about 0.9 ×
    pitch/diameter for the 3.6 in / 76.1 mm propeller);
  - 0.012 N·m/N reaction torque (540 W, ~80 % motor efficiency, 4608 rpm at
    75.5 N).
- The W30 charts have no points between 1350 and 1650 µs except 1500, so
  the ESC dead band is not known. The plugin ramps linearly to zero at
  1500 µs; measure the real dead band and add the points to `w30_table.py`.
- **Thrust vs. trim.** The vertical thrusters' centroid is 3.3 cm behind the
  centre of mass. With heave drag on the same line (above), a steady climb
  or dive in MANUAL stays within 1–4° even at full thrust. A sudden full
  command still nods the vehicle 10–25° for half a second, while it
  accelerates and drag has not built up yet; STABILIZE and ALT_HOLD hold it
  level.
