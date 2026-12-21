# Slalom görevi (slalom_mission)

RoboSub 2026 Task 2 (Avoid Debris). Üç set dikey boru var: her sette solda beyaz, ortada
kırmızı, sağda beyaz. Araç her seti kırmızının **kapıda seçtiği tarafta** kalacak şekilde
geçer (`side` kapı göreviyle aynı: `survey` = kırmızı sağda kalır, araç kırmızının solundan
geçer; `sar` = tersi). Derinlik borular arasında kalacak şekilde seçilir.

## Akış

```
Görev süresi
└─ Slalom görevi
   ├─ Hazırlık        EKF → rota ipucu (course_hint_deg = aracın yaw'ı)
   │                  → slalom_yolo_node + slalom_layer_detector active
   │                  → ALT_HOLD + arm → /rc_output/enable → search_depth'e dal
   ├─ Slalomu ara     20° adımlarla döner; ilk katmanın kırmızısı lock_min_hits kez görülüp
   │                  en az bir beyazı eşleşince kilitlenir; görülen boruların tarafına döner
   ├─ Slalomu tara    rota yönünün scan_deg sağına, soluna, sonra rotaya bakar; kadraj dışı
   │                  setler de haritaya girer (atlanan set = beyaz boruya çarpma)
   ├─ Yaklaş          ilk geçiş noktasının approach_dist gerisine, katman normaline bakarak
   │                  git → refine_s boyunca katmanları ölç
   ├─ Slalomdan geç   tüm öndeki katmanlardan geçen rota → FollowPath (HEADING_PATH);
   │                  harita değişince yeniden planlar, geçilen katmanları sayar
   └─ Bitir           hareketi durdur, algılamayı inactive yap
```

## Algılama: `slalom_yolo_node` + `auv_vision/slalom_layer_detector` (lifecycle)

Girdi RealSense'in renk görüntüsü (YOLO için) ve hizalı derinlik görüntüsüdür:
`/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`,
`.../color/camera_info`. Simde aynı topic'ler `realsense` rgbd_camera sensöründen köprüleniyor.

1. **YOLO** (`slalom_yolo_node`, `universal_yolo_node` programının ikinci örneği): renk
   görüntüsünden `red_pipe` / `white_pipe` kutularını `/slalom/detections`'a yayınlar.
   Model `auv_vision/models/slalom_yolo26n.pt` (YOLO26n, simden otomatik etiketli veriyle
   eğitildi; veri üretici `scripts/slalom_dataset/`). Kutunun başlığı görüntünün zaman
   damgasını taşır.
2. **Eşleştirme**: dedektör her kutu mesajını aynı zaman damgalı derinlik karesiyle eşler
   (`sync_slop_s`). `min_conf` altındaki ve `min_box_height_px`'ten kısa kutular atılır.
3. **Mesafe** (`utils/slalom_perception.py`): kutunun ortadaki `depth_band_frac` genişlikteki
   şeridindeki derinliğin yakın yüzdeliği ve boru boyundan (`fy · 0.9 m / h`) mesafe; tutarlıysa
   ağırlıklı birleştirilir (`fused`), değilse derinlik, derinlik yoksa boy (`size`). Tam görünen
   borunun metrik boyu 0.45–1.35 m dışındaysa elenir.
4. **Harita** (`utils/slalom_tracker.py`): ölçümler odom'a taşınır, her boru statik 2B KF ile
   izlenir (sınıf oylaması, üst/alt z ortalaması, yakın izlerin birleştirilmesi).
5. **Katmanlar** (`utils/slalom_layers.py`): kırmızılar rota yönündeki konumlarına göre
   sıralanır; her beyaz aynı sıradaki kırmızıya, rotaya dik sol/sağ ofsetine göre atanır.
   Ardışık kırmızılar arası `layer_max_gap`'ten (4 m) uzaksa zincir kopar; en çok katman + beyaz
   puanı alan zincir yayınlanır (havuzdaki başka nesnelerden doğan tekil sahte katmanlar elenir).
   Rota yönü aktifleşirken verilen `course_hint_deg` ile (yoksa ilk kırmızıyı görünce aracın
   yaw'ıyla) başlar, beyaz-beyaz doğrularının normaliyle düzeltilir. Katman normali ve orta derinliği yayınlanır.

Çıktı `/slalom/layers` (`auv_interfaces/SlalomLayers`), RViz için `/slalom/markers`,
abone varsa `/slalom/debug_image` (derinlik üstünde kutular, mesafe, güven) ve
`/slalom/yolo_debug/compressed` (renk görüntüsü üstünde YOLO kutuları). Aktifleşince harita sıfırlanır.

## Rota (`slalom_plan.py`, ROS'suz)

Her katman için geçiş noktası: kırmızı ile seçilen taraftaki beyazın orta noktası; beyaz
görülmediyse kırmızıdan normalin yanına `nominal_half_gap`. Derinlik katmanın boru orta
yüksekliği, boru üst/alt sınırlarından `depth_margin` içeride, `depth_min`/`depth_max` ile
sınırlı (`depth_mode: fixed` ise `pass_depth`). Rota her katmanda
`önce → geçiş → sonra` (`through_margin`, katman aralığının %35'inden büyük olmaz) ve son
katmandan `exit_dist` ileri. Araç bir katmanın düzlemini `pass_margin` kadar geçince katman
sayılır ve rotadan düşer.

## Çalıştırma

Simde tek komut (araç slalomun 3.25 m önünde doğar):

```
ros2 launch auv_bringup slalom_mission_sim.launch.py side:=survey
ros2 launch auv_bringup slalom_mission_sim.launch.py side:=sar
```

Argümanlar: `model`, `conf`, `use_depth`, `spawn_x/y/z/yaw`, `mission`,
`mission_delay_s`, `stack_delay_s`. Görevi tekrar denemek:

```
ros2 launch auv_bringup slalom_mission_sim.launch.py mission:=false
ros2 service call /arm std_srvs/srv/SetBool "{data: false}"
gz service -s /world/prototype_world/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "prototype_vehicle", position: {x: -4, y: 2, z: -1}, orientation: {w: 1}'
ros2 run auv_bt slalom_mission --ros-args \
  --params-file $(ros2 pkg prefix auv_bt)/share/auv_bt/config/slalom_mission.yaml \
  -p use_sim_time:=true -p side:=survey
```

Yalnızca algılama:

```
ros2 launch auv_bringup slalom_perception.launch.py
ros2 topic echo /slalom/layers
```

Araçta: RealSense `align_depth.enable:=true` ile açılmalı, sonra

```
ros2 launch auv_bringup slalom_mission.launch.py use_sim_time:=false mavlink_url:=/dev/ttyACM0
```

## Önemli parametreler

| Parametre | Varsayılan | |
|---|---|---|
| `side` | survey | kapıdaki tarafla aynı olmalı |
| `scan_deg` | 40 | kilitlenince tarama açısı (0 = tarama yok) |
| `approach_dist` | 2.0 | ilk geçişin ne kadar gerisinde durup ölçülür |
| `through_margin` / `exit_dist` | 0.5 / 1.0 | katmana dik giriş-çıkış ve son çıkış |
| `depth_mode` | layer | layer: boruların ortası, fixed: `pass_depth` |
| `num_layers` / `min_layers` | 3 / 1 | bu kadar geçilince biter / yeni katman gelmezse yeterli |
| `replan_shift_m` / `replan_freeze_m` | 0.15 / 0.8 | yeniden planlama eşiği, sıradaki geçişe bu kadar yakınken plan donar |
| `conf` (launch) | 0.4 | YOLO güven eşiği, dedektörün `min_conf`'u da aynı |
| algılama `depth_band_frac` | 0.34 | derinliğin okunduğu kutu ortası şeridi |
| algılama `fusion_rel_tol` | 0.35 | derinlik ile boy mesafesi bu oranda uyuşursa birleşir |

## Notlar

- Model yalnızca simde eğitildi; gerçek havuzda kayıt alıp birkaç yüz kareyle ince ayar
  yapılmalı. Model dosyası (`*.pt`) git'e girmez, `auv_vision/models/` altına elle konur.
- `depth_min`/`depth_max` odom z'sidir; aracı ışınlayınca EKF z kayabilir, sınırları buna göre
  geniş tut.
- Eski `auv_bt/slalom/slalom_bt.py` bu görevi kullanmıyor.
- Kapı + slalom birlikte: `auv_bt/course_mission/README.md`.
