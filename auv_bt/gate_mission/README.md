# Kapı görevi (gate_mission)

Kapıyı bulur, KF ile kilitlenir, seçilen yarının (survey / sar) önüne hizalanır ve kapıdan düz
bir hatta geçer. Araç kapıya **önden** yaklaşır. Rota takibini `auv_planning/path_follower`
(FollowPath action) yapar; Pixhawk yalnızca ALT_HOLD'da stabilizasyon, derinlik tutma ve motor
karıştırma yapar.

## Akış

```
Görev süresi (timeout)
└─ Kapı görevi
   ├─ Hazırlık        EKF bekle → YOLO + gate node active → ALT_HOLD + arm
   │                  → /rc_output/enable → arama derinliğine dal
   ├─ Kapıyı ara      başlangıç yönünden search_turn_step_deg (20°) adımlarla tam tur döner,
   │                  her yönde search_dwell_s bakar; kapı görülünce durur, "bulundu" der,
   │                  kilitlenene kadar bekler (kaybolursa dönmeye devam)
   ├─ Yaklaş          geçiş planı → ön nokta (kapıya approach_dist, geçiş yönüne bakarak)
   ├─ Hassaslaştır    ön noktada ölçüm topla → planı güncelle → yeniden hizalan
   │                  (kilit gelmezse eski planla devam)
   ├─ Kapıdan geç     ön nokta → kapı düzlemi → çıkış noktası (exit_dist), sabit yönle düz hat
   └─ Bitir           hareketi durdur, gate node + YOLO inactive
```

path_follower hiçbir modda pozisyon tutmaz: noktaları sırayla gezer, son noktaya toleransla
girdiği anda bitirir, bir kez sıfır komut yollar ve bırakır. Ondan sonra aracı yalnızca ALT_HOLD
tutar (derinlik, duruş, yön); yatayda sürüklenebilir. Başarısızlıkta FollowPath goal'u iptal
edilir. Pozisyon tutma ayrı bir katman olarak sonra eklenecek.

## Katmanlar

| Katman | Paket | Topic / servis |
|---|---|---|
| Algılama | auv_vision | `/yolo/detections` → `gate_estimation_node` (PnP + KF) → `/gate/pose` |
| Görev | auv_bt/gate_mission | `/gate/pose`, `/odometry/filtered` → `/follow_path` action |
| Rota + takip | auv_planning | path_follower: waypoint'ler → PID + lookahead → `/axis_demand` |
| Çıkış | auv_control | rc_output: `/axis_demand` → `pwm_router` (timeout, deadzone, enable) |
| Araç | auv_hardware | pixhawk_bridge2 → ArduSub (ALT_HOLD, RC override) |

Hepsi `odom` (ENU) çerçevesinde; kapı pozu doğrudan hedef olarak kullanılıyor. Odom yaw'ının
dünya yaw'ıyla aynı olması gerekmiyor.

### FollowPath action (`auv_interfaces/action/FollowPath`)

Goal: `waypoints` (Point[]), `heading_mode` (HEADING_PATH | HEADING_FIXED), `use_final_yaw`,
`final_yaw`, `timeout_s`. Sunucu aracın o anki pozunu başa ekler. Başarı: son nokta `tol_xy` /
`tol_z` içinde ve (varsa) son yaw `tol_yaw_deg` içinde; beklemeden döner. Feedback: segment, kalan mesafe, yaw hatası.
Başarı, cancel ya da timeout → sıfır komut, kontrol bırakılır. Yeni goal eskisini abort eder.

path_follower parametre moduyla (`waypoints` + `enabled`) da çalışıyor; son noktada `enabled`
kendini false yapar.

## Dosyalar

```
auv_bt/mission_common/            kapı ve slalom görevlerinin ortak parçaları
  geometry.py           Pose, wrap, yaw_of
  context.py            odom, araç durumu, FollowPath client (MissionContext)
  runner.py             BT tick döngüsü, parametre yükleme, main (run_mission)
  behaviours/
    lifecycle.py        lifecycle node'u active / inactive'e getir
    vehicle.py          mod + arm, SetBool servisleri
    motion.py           odom bekle, FollowPath ile git, bekle, iptal
    search.py           yerinde adım adım dönerek arama (SearchTurn)
    parameters.py       başka bir node'un double parametresini ayarla (SetRemoteDouble)
auv_bt/gate_mission/
  gate_plan.py          kapı pozu → ön nokta, geçiş noktası, çıkış (ROS'suz)
  context.py            GateContext: /gate/pose, kilit ölçütü
  behaviours/
    gate.py             kapı arama (SearchTurn), kilit, geçiş planı
  gate_mission_bt.py    ağaç + main
auv_bt/config/gate_mission.yaml
auv_planning/config/path_follower.yaml
auv_bringup/launch/gate_mission.launch.py       araç / sim ortak stack + BT
auv_bringup/launch/gate_mission_sim.launch.py   Gazebo + ArduSub SITL + yukarıdaki
```

## Simde çalıştırma

Tek komut (Gazebo, 5 s sonra ArduSub SITL, `stack_delay_s` sonra stack, ardından BT):

```
ros2 launch auv_bringup gate_mission_sim.launch.py side:=survey
```

Argümanlar: `ardupilot_dir` (~/ardupilot), `ardusub`, `side`, `mission`, `mission_delay_s`,
`stack_delay_s`. `mission:=false` ile BT açılmaz, sonra elle:

```
ros2 run auv_bt gate_mission --ros-args \
  --params-file $(ros2 pkg prefix auv_bt)/share/auv_bt/config/gate_mission.yaml \
  -p use_sim_time:=true -p side:=survey
```

Aracı başlangıca almak:

```
gz service -s /world/prototype_world/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "prototype_vehicle", position: {x: -9, y: 5, z: -1}, orientation: {w: 1}'
```

`system_sim.launch.py` ile birlikte **çalıştırma**: thruster_mixer da `pwm_router` yayınlar.

VS Code (snap) terminalinden açınca Gazebo GUI ve MAVProxy konsolu `GLib-GIO-ERROR` ile
çökebilir. Normal bir terminalden aç ya da `GTK_*`, `GIO_*`, `GSETTINGS_SCHEMA_DIR`
değişkenlerini temizleyip `XDG_DATA_DIRS` / `XDG_CONFIG_DIRS`'i `*_VSCODE_SNAP_ORIG`
değerlerine geri al.

## Araçta çalıştırma

```
ros2 launch auv_bringup gate_mission.launch.py use_sim_time:=false \
  mavlink_url:=/dev/ttyACM0 \
  image_topic:=<kamera image> camera_info_topic:=<kamera camera_info> side:=survey
```

Kontrol listesi:

- Kamera kalibrasyonu `camera_info`'da doğru olmalı (distortion dahil); PnP buna bağlı.
- `/odometry/filtered` DVL kilitliyken gelmeli; odom eskiyse path_follower goal'u reddeder.
- `search_depth` odom z'sidir (yüzey ≈ 0); kapı merkezi yüksekliğine göre seç.
- İlk denemede `approach_dist` büyük, `max_xy` küçük tut; havuzda `kp_xy` / `max_xy` ayarla.
- Kill switch ve mod değişikliği her zaman Pixhawk tarafında; demand gelmezse rc_output
  nötre döner (timeout).

## Önemli parametreler

| Parametre | Varsayılan | |
|---|---|---|
| `side` | survey | önden bakınca survey solda, sar sağda |
| `side_offset` | 0.762 | kapı merkezinden yarının ortasına (m) |
| `approach_dist` | 3.5 | ön nokta; ≥ ~3 m olmalı ki kapı kadraja sığsın |
| `exit_dist` | 1.5 | kapı düzleminden sonra gidilecek mesafe |
| `search_depth` | -1.0 | odom z; kapı merkezi yüksekliğine yakın olmalı |
| `search_turn_step_deg` | 20 | arama dönüş adımı; ilk yön aracın dalıştaki yaw'ı |
| `search_dwell_s` | 2.0 | her yönde bakma süresi |
| `lock_sigma_xy` / `lock_sigma_yaw_deg` | 0.15 / 5 | kilit için KF belirsizliği |
| `lock_min_updates` | 10 | son `lock_window_s` (2 s) içinde en az bu kadar ölçüm |

path_follower: `tol_xy` 0.2, `tol_z` 0.15, `tol_yaw_deg` 5, `max_xy` 0.06, `lookahead` 1.0,
`align_before_move` true (`auv_planning/config/path_follower.yaml`).

## Notlar

- Kapının yaw tahmini araca göre tersse (aracı kapının arkasında gösteriyorsa) plan 180°
  çevrilir: görev önden giriş varsayar.
- Simde havuz tabanı x ≈ -10.5'ten sonra bitiyor; orada DVL kilit kaybeder, surge/sway
  durur. Başlangıç noktası tabanın üstünde olmalı.
