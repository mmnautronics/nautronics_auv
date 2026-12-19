# auv_c2 – Komuta Kontrol (K-K) software

Command & control software for the TEKNOFEST 2027 İnsansız Su Altı Sistemleri
Yarışması, **İleri Kategori** (şartname 7.2.3, 7.3.1, 7.3.2). It has two
parts:

- **`c2_bridge`** – a ROS 2 node that runs **on the vehicle**. It turns the
  vehicle's own estimates (EKF odometry, DVL/sonar altitude, YOLO
  detections, camera) into what the referee has to see: geographic position,
  trail (seyir izi), square entries, surfacing, detection record, mission
  timer. It also offers the Start / Abort / plan-upload services.
- **Foxglove / Lichtblick extension** – the panels on the operator laptop:
  map with ruler and waypoint editing, mission control buttons and timer,
  detection snapshot, event log, telemetry. The live camera is the built-in
  Image panel; `layouts/c2_competition.json` puts them on screen like the
  example in the şartname. They live in their own repository,
  [mmnautronics/nautronics_c2_ui](https://github.com/mmnautronics/nautronics_c2_ui), because they run only on the laptop and are built with
  npm, not colcon.

All decisions and control stay on the vehicle (7.2.2 *Araç Üzerinde
Otonomi*); the laptop only displays and sends the referee's Start and the
Abort.

## Architecture

```
 operator laptop (Lichtblick or Foxglove)          vehicle (ROS 2 Humble)
 ┌──────────────────────────────────────┐        ┌───────────────────────────────────────────┐
 │ C2 Telemetry │ C2 Map      │ C2 Mission│  ws    │ foxglove_bridge :8765                      │
 │ C2 Event Log │ (Leaflet)   │ Control   │◀──────▶│   subscribe: any topic                     │
 │              │             │ C2 Detect.│ tether │   services:  ^/c2/.*  only                 │
 │              │             │ Image     │        │   client publish: disabled, params: off    │
 └──────────────────────────────────────┘        │                                            │
                                                  │ c2_bridge                                  │
   /odometry/filtered (robot_localization EKF) ──▶│   geo position, trail, squares, surfacing, │
   /waterlinked_dvl_driver/velocity_report ─────▶│   finish, timer, detection record          │
   /sonar (Ping1D, optional) ───────────────────▶│   ──▶ /c2/* topics (table below)            │
   /yolo/detections (auv_vision) ───────────────▶│   ◀── /c2/upload|start|abort|reset services │
   /camera/front (+ camera_info) ───────────────▶│   ──▶ /rc_output/enable=false, /arm=false   │
   /mission/finished (std_msgs/Empty, optional) ▶│       on Abort                              │
   GNSS NavSatFix (optional) ───────────────────▶│                                            │
                                                  └───────────────────────────────────────────┘
```

The pure logic (geodesy, plan validation, square entry, surfacing, trail
freeze, detection confirmation and location) is ROS-free
(`auv_c2/geo.py`, `plan.py`, `monitor.py`, `detection.py`, `annotate.py`)
and unit tested; `c2_bridge_node.py` only wires it to ROS.

## Running

### On the vehicle (competition)

```bash
ros2 launch auv_c2 c2.launch.py
# optional: a plan prepared before the match
ros2 launch auv_c2 c2.launch.py plan_file:=/path/to/plan.yaml
```

Arguments: `bridge` (default `true`, starts foxglove_bridge), `port`
(8765), `address` (0.0.0.0), `config` (default `config/c2_bridge.yaml`),
`plan_file`, `use_sim_time` (false). Start it next to the usual vehicle
bringup (EKF, DVL, camera, YOLO).

foxglove_bridge is started locked down: only `services`, `connectionGraph`
and `assets` capabilities, only `/c2/*` services may be called, and clients
may not publish topics or change parameters. So the only things the laptop
can send over the tether are the four C2 services below.

The laptop may still subscribe to any topic, so YOLO debug images,
`/yolo/detections`, odometry and so on can be viewed in the same window.
For development that needs publishing, parameters or other services, start
`c2.launch.py bridge:=false` and your usual foxglove_bridge (not both on
port 8765).

### On the laptop – Lichtblick (recommended, MPL-2.0)

1. Get `nautronics.nautronics-c2-<version>.foxe` from the CI artifact
   `nautronics-c2-foxe` of [mmnautronics/nautronics_c2_ui](https://github.com/mmnautronics/nautronics_c2_ui), or build it there
   (`npm ci && npm run package`).
2. Drag the `.foxe` file onto the Lichtblick window, or install it from the
   extensions page of the app settings.
3. *Open connection → Foxglove WebSocket* `ws://<vehicle-ip>:8765`.
4. *Layouts → Import* `layouts/c2_competition.json` from nautronics_c2_ui.

### On the laptop – Foxglove

Same steps: install the `.foxe` (drag & drop or *Settings → Extensions*),
open a *Foxglove WebSocket* connection to `ws://<vehicle-ip>:8765`, import
the layout. The panels only use API that both apps share.

### Offline map

The map needs no internet. By default it draws a 10 m metric grid around
the start point. In the C2 Map panel settings you can instead give a local
tile server URL (tiles downloaded before the match, e.g.
`http://localhost:8080/{z}/{x}/{y}.png`) or a georeferenced image of the
venue with its corner coordinates.

### Match procedure

1. Before the match: enter the start point, Kare 1 and Kare 2 centres (size
   ≥ 4 m, rotation) in *Planı Düzenle* or by clicking the map, and the
   route (≥ 3 points; *Kare 1 → Kare 2 → Varış* helper).
2. The referee gives the finish point: type it in *Varış* (or click the
   map); *Planı Araca Yükle* sends the plan (`/c2/upload_mission`). The
   badge shows when the laptop plan and the vehicle plan differ.
3. The vehicle sits at the start point; *Konum kestirimi* turns green.
4. The referee presses **Görevi Başlat** (click, then confirm). From now on
   the plan cannot be changed and nothing else is sent to the vehicle.
5. **Görevi İptal Et** stops the mission immediately (one click):
   `/rc_output/enable = false` and disarm.
6. When the vehicle reaches the finish (surfacing inside the 4 m radius by
   default), the last trail point is marked with a red diamond and its
   distance to the planned finish is shown; no new trail points are drawn.
   The referee can also measure it with the *Mesafe Cetveli* (it snaps to
   the last point and the finish).

### Simulation (clearly separate)

```bash
ros2 launch auv_c2 c2_sim.launch.py      # Gazebo + ArduSub SITL + C2, demo plan
```

`c2_sim.launch.py` is the only launch file that sets `use_sim_time`. The
node then reports `MissionStatus.simulation = true`, every panel shows a red
**SİMÜLASYON VERİSİ — YARIŞMA DEĞİL** banner and the detection snapshot
carries "SIMULASYON". `config/sim_plan.yaml` is a demo plan for the
simulator only. The competition launch (`c2.launch.py`) never starts a
simulator and the panels never generate data themselves: everything they
show comes from the vehicle's topics (şartname 7.3.2.3: simulated data on the
K-K screen = 0 points).

## Topics and services

Messages are in `auv_interfaces` (see its README).

| Name | Type | QoS | Content |
|------|------|-----|---------|
| `/c2/telemetry` | `auv_interfaces/VehicleTelemetry` | `publish_rate_hz` (5 Hz) | lat/lon (vehicle estimate), east/north, heading (kerteriz, compass deg), altitude above seabed (irtifa), depth, speed |
| `/c2/fix` | `sensor_msgs/NavSatFix` | same | same position for generic tools |
| `/c2/status` | `auv_interfaces/MissionStatus` | latched | state, timer, squares entered/surfaced, surfacing count/time, detection, finish distance, trail frozen, simulation flag |
| `/c2/trail` | `auv_interfaces/GeoTrail` | latched, `trail_rate_hz` | seyir izi (lat/lon/mission time), `frozen` after finish |
| `/c2/events` | `auv_interfaces/MissionEvent` | transient local, depth 50 | each event once |
| `/c2/event_log` | `auv_interfaces/MissionEventLog` | latched | whole log (late joiners) |
| `/c2/mission_plan` | `auv_interfaces/MissionPlan` | latched | plan on the vehicle |
| `/c2/route_local` | `nav_msgs/Path` (odom frame) | latched | plan route in the EKF frame, for the autonomy |
| `/c2/detection` | `auv_interfaces/TargetDetection` | latched | confirmed detection: time, class, bbox, snapshot JPEG, estimated lat/lon, square |
| `/c2/detection/image` | `sensor_msgs/CompressedImage` | latched | annotated snapshot (bbox + time + coordinates burnt in) |
| `/c2/camera/compressed` | `sensor_msgs/CompressedImage` | sensor data | live camera preview (JPEG, ≤ 640 px, 10 Hz; only encoded while someone subscribes) |

| Service | Type | Effect |
|---------|------|--------|
| `/c2/upload_mission` | `auv_interfaces/UploadMission` | validate and store plan; refused while RUNNING |
| `/c2/start_mission` | `std_srvs/Trigger` | READY → RUNNING (needs plan + fresh odometry) |
| `/c2/abort_mission` | `std_srvs/Trigger` | RUNNING → ABORTED; always sends `/rc_output/enable=false` and disarm |
| `/c2/reset_mission` | `std_srvs/Trigger` | back to READY after a run (refused while RUNNING) |

Inputs: `/odometry/filtered` (`nav_msgs/Odometry`, ENU odom frame),
`/waterlinked_dvl_driver/velocity_report` (`marine_acoustic_msgs/Dvl`,
altitude) or `/sonar` (`sensor_msgs/Range`), `/yolo/detections`
(`auv_interfaces/DetectionArray`), `/camera/front` (+ `camera_info`),
optional GNSS `NavSatFix`, optional depth `Float64`, optional
`/mission/finished` (`std_msgs/Empty`). All names are parameters in
`config/c2_bridge.yaml`.

## How the numbers are made

- **Position.** `datum_mode` picks how the EKF odom frame is tied to the
  earth:
  - `start_point` (default): when the plan is uploaded / the mission starts,
    the vehicle's current odom position is the plan's start point (the
    vehicle is placed there before the match, 7.2.1). `frame_rotation_deg`
    rotates odom into true east/north (e.g. magnetic declination if the EKF
    yaw is magnetic).
  - `gps`: same moments, but the vehicle's position is taken from a fresh
    NavSatFix (`gps_topic`) instead of the plan's start point; without a
    fix it falls back to the start point and says so in the event log.
    Position corrections during the mission (surfacing) are left to the
    vehicle's EKF.
  - `fixed`: `fixed_datum_lat/lon` is odom (0, 0).
  Conversion uses a WGS84 local tangent plane (error < 1 cm over the 100 m
  field).
- **Heading** is the compass bearing (0 = north, clockwise) of the odom yaw
  after `frame_rotation_deg`.
- **Altitude (irtifa)** comes from the DVL (`altitude` field) or the Ping1D
  sonar; invalid readings are shown as invalid, never invented.
- **Depth** = `odom_surface_z − z` or the optional depth topic.
- **Square entry** (*Kare Giriş Bildirimi*): the first time the estimated
  position is inside a square (border counts) while RUNNING an event
  "Kare 1'e giriş mm:ss" is logged and shown on the map. Squares the vehicle
  is already in at Start do not count; leaving needs `square_exit_margin_m`.
- **Surfacing**: depth < `surface_depth_m` for `surface_debounce_s`, with
  hysteresis. Count and total time are shown against the GPS-on-vehicle
  limits (5 times / 60 s).
- **Finish** (`finish_trigger`): `surface_in_radius` (default: surfacing
  within `finish_radius_m` = 4 m after having left it), `enter_radius`, or
  `external` (`/mission/finished` from the autonomy). The final trail point
  is the position at that moment; the trail is then frozen.
- **Detection**: YOLO detections of `target_classes` (`''` = any class of
  the target model) with confidence ≥ `min_confidence` in
  `min_consecutive` frames are confirmed once. The camera frame of the
  detection is stored with its box. Location: `range+bearing` when the
  detector gives a distance (PnP), otherwise `bbox+altitude` for a
  down-looking camera, otherwise `vehicle_position`. The estimated point is
  matched to Kare 1 / Kare 2.

## Şartname traceability

| Şartname item | Where |
|---|---|
| 7.2.3 **Harita** (online or offline) | C2 Map panel: Leaflet, metric grid / local tiles / venue image – works offline |
| 7.2.3 **Mesafe Cetveli** (metres) | C2 Map → *Mesafe Cetveli*: two clicks, haversine distance in m (+ bearing), snaps to last trail point, finish, waypoints, object, vehicle |
| 7.2.3 **Rota Noktaları** ≥ 3, typed or clicked | C2 Map → *Waypoint Tanımla* (click, drag) and *Planı Düzenle* (typed: decimal, DMM, DMS, N/S/E/W or K/G/D/B); validation warns under 3 points; `/c2/upload_mission` |
| 7.2.3 **Görevi Başlat / İptal Et** | C2 Mission Control: Start (confirm), Abort (one click, immediate thruster stop) → `/c2/start_mission`, `/c2/abort_mission` |
| 7.2.3 **Canlı Bilgi Ekranı**: position, trail, altitude, heading in a separate window | C2 Telemetry panel (position, irtifa, kerteriz, depth, speed); trail and vehicle on C2 Map |
| 7.2.3 **Kamera** in a separate area | built-in Image panel on `/c2/camera/compressed` |
| 7.2.3 / 7.3.1 **Hedef Tespit Gösterimi**: snapshot with box, estimate on map with a different icon, which square | C2 Detection panel (snapshot + bbox, "TESPİT: OBJE (KARE 2)"); red pin on C2 Map with square name |
| 7.3.1 **Canlı Veri Akışı**: irtifa, kerteriz, position, trail, camera | Telemetry, Map, Image panels |
| 7.3.1 **Varış Noktası**: last trail point marked differently, no new points after | `GeoTrail.frozen`; red diamond "SON NOKTA" with distance to finish; trail not extended |
| 7.3.1 referee enters finish as a waypoint, referee presses Start | *Varış* tool / field; Start button; plan locked while running |
| 7.2.2 / 7.3.2.3 no commands during the mission | bridge: no client publishing, no parameters, services `/c2/*` only; upload refused while running; only Abort accepted |
| 7.3.2.3 no simulated data on the screen | panels show only received messages; sim only via `c2_sim.launch.py`, red banner + `simulation` flag |
| 7.3.1 GNSS on vehicle: ≤ 5 surfacings, ≤ 60 s | surfacing count/time in Mission Control (warns), surfacing marks on map, events |
| Table 4 **Tespit Kaydı Bonusu** (+5) | detection time and estimated coordinates written on the snapshot and in the C2 Detection panel and on the map label |
| Table 4 **Kare Giriş Bildirimi Bonusu** (+5) | automatic "Kare 1'e giriş 01:02" banner on the map + event log, for both squares |
| Table 4 **Kusursuz Seyir** (+10) | not decided by the C2 (autonomy); the event log shows every surfacing and its square |
| extra: mission timer | Mission Control: elapsed / 10:00, `TIME_LIMIT` event |
| extra: event log | C2 Event Log (`/c2/event_log`) |
| 7.2.3 licences cited in the KTR | section below |

## Licences (for the KTR)

| Component | Use | Licence |
|---|---|---|
| [Lichtblick](https://github.com/lichtblick-suite/lichtblick) | operator UI (recommended) | MPL-2.0 |
| [Foxglove](https://foxglove.dev) | operator UI (alternative) | proprietary (free tier); last open source version 1.87 was MPL-2.0 |
| [foxglove_bridge](https://github.com/foxglove/ros-foxglove-bridge) | WebSocket server on the vehicle | MIT |
| [@foxglove/extension](https://github.com/foxglove/extension) (types) / [create-foxglove-extension](https://github.com/foxglove/create-foxglove-extension) (build) | extension API and build tool | MIT |
| [Leaflet](https://leafletjs.com) 1.9.4 | map (bundled) | BSD-2-Clause |
| [React](https://react.dev) 18 | panel UI (bundled) | MIT |
| ROS 2 Humble, rclpy, cv_bridge | vehicle side | Apache-2.0 / BSD |
| OpenCV | snapshot annotation | Apache-2.0 |
| Map tiles (only if used) | background | depends on the source: e.g. OpenStreetMap tiles are ODbL and need "© OpenStreetMap contributors" in the tile attribution setting |

Our code: `auv_c2` Python package Apache-2.0; the extension
(nautronics_c2_ui) MPL-2.0, same as Lichtblick. Its
`THIRD_PARTY_NOTICES.md` carries the licence texts of the bundled
libraries.

## Tests

```bash
python3 -m pytest auv_c2/test           # ROS-free logic, message sync
```

CI runs them in the `unit-tests` job and builds the package in the ROS job.
The panels have their own tests in nautronics_c2_ui; one of them compares
its TypeScript message types with `auv_interfaces/msg`, so change the C2
messages in both repositories together.

## Assumptions

Decisions taken without an answer from the organisers or the team; change
them in `config/c2_bridge.yaml` or the code.

- **Target object** shape, size and colour are not announced yet
  (7.2.1). `target_classes: ['']` accepts any class of the YOLO model
  loaded for the target; set it to the class name once the model exists.
  `min_confidence` 0.6 and `min_consecutive` 5 are guesses.
- **GNSS**: there is no GNSS driver in the repo. Default `datum_mode:
  start_point` ties the EKF frame to the start coordinate given by the
  referees. If a GNSS on the vehicle or on a buoy is used, set `gps_topic`
  and `datum_mode: gps`. For a GNSS buoy (7.3.1) the buoy position would
  need its own integration – not implemented.
- **EKF frame**: `/odometry/filtered` is ENU with x = east when
  `frame_rotation_deg` = 0. If the EKF uses magnetic north, put the
  declination there. Not verified on the real vehicle.
- **Finish detection**: default `surface_in_radius` (the 30-point item is
  "Varış Noktasında Yüzeye Çıkış"). The radius is armed only after the
  vehicle left it, because the finish is near the start.
- **Abort** = `/rc_output/enable` false + disarm (`/arm` false). The
  hardware emergency stop stays the real safety device.
- **Camera preview** is downscaled JPEG (≤ 640 px, quality 70, 10 Hz) to
  keep the tether link light; the detection snapshot is full size.
- **Detection snapshot** has the box and text burnt in (so a screenshot of
  the image alone carries the Tespit Kaydı information).
- Wall-clock time on the snapshot is only written for real runs.
- Licence of `auv_c2` (Apache-2.0) and of the extension (MPL-2.0) chosen by
  us; the other packages still say `TODO`.

## Open questions / gaps

- **The autonomy does not wait for Start yet.** The existing BT missions
  (`auv_bt`) start right after launch. `auv_bt/mission_common/behaviours/c2.py`
  adds `WaitForC2Start` (waits for `/c2/status.state == RUNNING`) and
  `C2NotAborted` (fails on ABORTED) for the competition tree, but no tree
  uses them yet, and none drives the route from `/c2/route_local` /
  `/c2/mission_plan`: the İleri category mission tree does not exist yet.
  Until then the Abort button still stops the thrusters
  (`/rc_output/enable`) and disarms.
- The autonomy should publish `/mission/finished` if `finish_trigger:
  external` is wanted.
- Object location accuracy depends on the detector: `range+bearing` needs
  the PnP distance (`DetectedObject.distance`) for the target model.
- `marine_acoustic_msgs` must be installed on the vehicle (it already is
  for the DVL driver) – the node imports it only when `altitude_source:
  dvl`.
- How the referees want the final distance measured (ruler vs. the
  automatic "Varışa uzaklık") – both are shown.
- Ask the organisers whether a georeferenced venue image or coordinates of
  the field corners will be given (for a better offline background).
