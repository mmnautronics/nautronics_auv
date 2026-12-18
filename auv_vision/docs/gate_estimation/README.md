# Kapı tahmini (gate estimation)

YOLO'nun kapı parçası tespitlerinden kapının merkezini ve yönünü bulan hat, bunu simde
ground truth ile ölçen araçlar ve kaydedilen veriyle çalışan testler.

| Doküman | İçerik |
|---|---|
| [README.md](README.md) | Hat, dosyalar, nasıl çalıştırılır (bu dosya) |
| [CSV_FORMAT.md](CSV_FORMAT.md) | Kayıt CSV'sinin ve JSON metadata'sının sütunları |
| [FINDINGS.md](FINDINGS.md) | Simde ölçülen sonuçlar, bulunan sorunlar, açık işler |

## Hat

```
/camera/front ──> universal_yolo_node ──> /yolo/detections
                                              │
                    /camera/front/camera_info ┤
                                              ▼
                                     gate_estimation_node
   1. sınıf başına en güvenli tespit (min_confidence)
   2. görüntü kenarına değen bbox'ları at (edge_margin_px)
   3. her parçanın bbox köşeleri  <->  kapı çerçevesindeki 3B köşeleri
   4. TÜM parçalarla tek solvePnP (IPPE, düzlemsel)  ->  center_cam, R_cam_gate
   5. TF ile odom'a taşı (odom <- base_link (EKF) <- kamera)
                                              │
                                              ▼
                                         /gate/pose  (odom, PoseStamped)
```

Neden tek solvePnP: bacaklar 7.6 cm genişliğinde; tek başına bir bacağın 4 köşesiyle
dönüş neredeyse belirsiz. Bütün parçalar birlikte ~3 m genişliğinde bir nokta kümesi
oluşturur, yaw çok daha iyi oturur. Nesne noktalarının orijini kapı merkezi olduğu için
`tvec` doğrudan kapı merkezidir.

### Çerçeveler

| Çerçeve | Eksenler |
|---|---|
| Kapı | X sağ, Y aşağı, Z geçiş yönü; orijin kapı merkezi (bacak ortası) |
| Kamera (optical) | X sağ, Y aşağı, Z ileri (`front_camera_optical_frame`) |
| Köşe sırası | Her yerde sol-üst, sağ-üst, sağ-alt, sol-alt |

## Dosyalar

| Dosya | Ne yapar |
|---|---|
| `auv_vision/gate_estimation_node.py` | Yukarıdaki hat (ROS node) |
| `auv_vision/gate_detect_config.py` | Parça geometrisi. **Anahtar = YOLO modelinin sınıf numarası** |
| `utils/estimation_helper.py` | ROS'suz geometri: köşeler, en iyi tespit, kenar kontrolü, `solve_gate_pnp`, `transform_to_odom` |
| `auv_vision/gate_pnp_recorder.py` | Simde her karede tespit + PnP + ground truth'u CSV'ye yazar |
| `auv_vision/gate_teleport_sweep.py` | Aracı kapının önünde rastgele pozlara ışınlar (Gazebo `set_pose`) |
| `auv_vision/gate_detection_dataset.py` | Işınlama + kayıt tek script'te: kapının önü ve arkası, her tespit bir satır, PnP yok ([aşağıda](#tespit-veri-seti-gate_detection_dataset)) |
| `utils/gate_pnp_dataset.py` | CSV okuma, PnP'yi offline tekrar çözme, hata raporu (ROS'suz) |
| `test/test_gate_estimation.py` | Geometri helper'larının birim testleri (sentetik) |
| `test/test_gate_pnp_dataset.py` | Kaydedilmiş sim verisiyle doğruluk testleri |
| `test/data/gate_pnp_sim_sample.{csv,json}` | Örnek kayıt (1016 kare, 40 poz) |
| `auv_bringup/launch/gate_estimation.launch.py` | YOLO + gate node (+ EKF, + isteğe bağlı recorder) |

## Çalıştırma

### Normal kullanım

Gazebo ayrı başlatılır. YOLO ve gate node lifecycle'dır; launch ikisini kendiliğinden
configure + activate eder (`autostart:=false` ile elle/BT ile yönetilir).

```bash
colcon build --packages-select auv_vision auv_bringup
ros2 launch auv_bringup gate_estimation.launch.py model:=/tam/yol/model.pt
ros2 topic echo /gate/pose
```

Argümanlar: `model`, `conf` (YOLO ve gate node'un `min_confidence`'ı), `max_reproj_rmse_px`
(10), `min_parts` (2), `autostart`, `use_ekf` (EKF başka yerde açıksa `false`),
`image_topic`, `camera_info_topic`, `record`, `record_dir`.

### Tek komutla veri seti kaydı

```bash
ros2 launch auv_bringup gate_dataset.launch.py model:=/tam/yol/model.pt samples:=300
```

Hattı açar, model yüklensin diye `dataset_delay_s` (12 s) bekler, `gate_detection_dataset`'i
çalıştırır, bitince kendiliğinden kapanır. Diğer argümanlar: `back_ratio`, `min_dist`,
`max_dist`, `frames_per_pose`, `seed`, `output_dir`.

### Simde doğruluk kaydı almak

```bash
# Terminal 1: hat + recorder
ros2 launch auv_bringup gate_estimation.launch.py model:=best.pt record:=true
ros2 lifecycle set /universal_yolo_node configure && ros2 lifecycle set /universal_yolo_node activate

# Terminal 2: rastgele ışınlama (sim zamanıyla; RTF ~0.7'de 300 poz ~11 dk)
ros2 run auv_vision gate_teleport_sweep --ros-args -p use_sim_time:=true -p samples:=300

# Bitince Terminal 1'de Ctrl+C
#   -> ~/gate_pnp_logs/gate_pnp_<tarih>.csv  ve  .json
```

Recorder açılırken ilk ground truth pozunu log'a basar; spawn noktası `(-9, 5, ...)`
civarında olmalı. `(0, 0, 0)` civarındaysa `/odom` dünya pozu değil demektir.

`gate_teleport_sweep` parametreleri: `samples`, `dwell_s` (her pozda bekleme, varsayılan
1.5 s), `min_dist`/`max_dist` (2–10 m), `max_view_angle_deg` (±50°), `depth_jitter_m`,
`heading_jitter_deg` (±15°, kapı kadrajda kaysın diye), `min_z`/`max_z`, `seed`,
`return_to_start`.

Ground truth her kare için `/odom`'dan zaman damgasıyla eşlenir; ışınlamadan sonra aracın
biraz sürüklenmesi sonucu bozmaz.

### Tespit veri seti (gate_detection_dataset)

Sadece ham veri: modelin tespitleri + o karedeki kapının gerçek pozu. PnP çalıştırmaz,
gate node'a ihtiyaç duymaz; sim ve aktif YOLO yeterli.

```bash
ros2 run auv_vision gate_detection_dataset --ros-args -p use_sim_time:=true -p samples:=200
#   -> ~/gate_pnp_logs/gate_detections_<tarih>.csv  ve  .json
```

Her poz için: araç ışınlanır, `/odom` aracı yeni konumda gösterene kadar beklenir, ardından
`settle_s` (0.6 s) sonra gelen `frames_per_pose` (3) kare yazılır. Pozların `back_ratio`
(%35) kadarı kapının arkasındandır (`side=back`, `gate_yaw_deg` ~±180°). Bitince araç
başlangıç konumuna döner.

CSV'de **her satır bir tespit**; tespit olmayan karede de bir satır vardır (`n_det=0`,
tespit sütunları boş). Sütunlar:

| Sütun | Açıklama |
|---|---|
| `sample`, `frame` | Poz numarası, pozdaki kare numarası |
| `stamp_s` | Kare zaman damgası (sim, s) |
| `side` | `front` (geliş yönü) / `back` |
| `veh_x_m`, `veh_y_m`, `veh_z_m`, `veh_yaw_deg` | Aracın dünya pozu (ground truth) |
| `gate_x_m`, `gate_y_m`, `gate_z_m` | Kapı merkezi, kamera optical çerçevesinde (sağ, aşağı, ileri) |
| `gate_dist_m`, `gate_bearing_deg`, `gate_yaw_deg` | Gerçek mesafe, yatay açı, kapının kameraya göre yaw'ı |
| `gate_rx`, `gate_ry`, `gate_rz` | Gerçek `R_cam_gate`, rotation vector (rad) |
| `n_det`, `det` | Karedeki tespit sayısı, tespitin sırası |
| `class_id`, `part` | Model sınıfı ve parça adı |
| `conf` | Güven |
| `bbox_cx_px`, `bbox_cy_px`, `bbox_w_px`, `bbox_h_px` | Bbox merkezi ve boyutu (piksel) |

JSON: kamera K/D, kapının dünya pozu, `T_base_cam`, sınıf numarası → parça eşlemesi,
parametreler, sütun açıklamaları, özet.

### Kaydı analiz etmek ve test etmek

ROS gerekmez.

```bash
cd auv_vision
# Hata raporu: kayıt anındaki config ile ve şu anki config ile
python3 -m utils.gate_pnp_dataset ~/gate_pnp_logs/gate_pnp_<tarih>.csv

# Testler (varsayılan: test/data/*.csv)
python3 -m pytest test/test_gate_pnp_dataset.py -s
# Kendi kaydınla (dosya, virgüllü liste ya da klasör)
GATE_PNP_CSV=~/gate_pnp_logs python3 -m pytest test/test_gate_pnp_dataset.py -s
```

`test_gate_pnp_dataset.py` içindeki testler:

| Test | Kontrol |
|---|---|
| `test_dataset_not_empty` | Kayıtta en az bir kare var |
| `test_ground_truth_is_sane` | Zaman eşlemesi ≤ `max_gt_dt_s`, kapı kameranın önünde, R ortonormal |
| `test_replay_reproduces_recorded_estimate` | Kayıt anındaki config ile tekrar çözünce recorder'ın tahmini birebir çıkıyor (CSV ile kodun tutarlı olduğunu gösterir) |
| `test_accuracy_with_current_config` | Şu anki `gate_detect_config` ile hata hedefleri tutuyor. `-s` ile mesafe ve parça sayısına göre tablo basar |

Hedefler dosyanın başında: merkez medyan ≤ 0.25 m, p90 ≤ 0.60 m; yaw medyan ≤ 5°,
p90 ≤ 15°. **Şu anki config ile bu test kırmızı**; sebebi [FINDINGS.md](FINDINGS.md)'de.

Config'i ya da `estimation_helper`'ı değiştirdiğinde aynı CSV ile testi tekrar çalıştırman
yeterli: veri sabit, sadece çözüm değişir, önce/sonra doğrudan karşılaştırılır.
