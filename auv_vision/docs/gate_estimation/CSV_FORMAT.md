# Kayıt formatı

`gate_pnp_recorder` her çalıştırmada iki dosya yazar:

- `gate_pnp_<tarih>.csv`: kapının en az bir parçasının görüldüğü her kare için bir satır
- `gate_pnp_<tarih>.json`: aynı kaydın metadata'sı

İkisi birlikte kullanılır; `utils/gate_pnp_dataset.load_dataset()` JSON'u CSV'nin adından
bulur.

Tüm pozlar **kamera optical çerçevesinde** (x sağ, y aşağı, z ileri). Bu sayede EKF hatası
işe karışmaz; sadece YOLO bbox + PnP hatası ölçülür.

## CSV sütunları

### Kare ve tespitler

| Sütun | Açıklama |
|---|---|
| `stamp_s` | Tespit mesajının zaman damgası (sim zamanı, s) |
| `n_parts_detected` | `min_confidence` üstündeki farklı parça sayısı |
| `n_parts_used` | Kenara değmediği için PnP'ye giren parça sayısı |
| `parts_used` | PnP'ye giren parçalar, `;` ile ayrılmış |
| `<parça>_conf` | Sınıf başına en güvenli tespitin güveni |
| `<parça>_cx`, `_cy`, `_w`, `_h` | Ham bbox: merkez ve boyut (piksel) |
| `<parça>_used` | 1: PnP'ye girdi, 0: görüntü kenarına değdi; tespit yoksa boş |

`<parça>`: `gate_left_leg`, `gate_survey_img`, `gate_divider`, `gate_sar_img`,
`gate_right_leg`.

### Kamera

| Sütun | Açıklama |
|---|---|
| `fx`, `fy`, `cx`, `cy` | Intrinsics (piksel). Distortion JSON'da |
| `img_w`, `img_h` | Görüntü boyutu |

### Ground truth

| Sütun | Açıklama |
|---|---|
| `gt_dt_s` | Tespit ile en yakın `/odom` mesajı arasındaki zaman farkı (s) |
| `veh_gt_x/y/z`, `veh_gt_qx/qy/qz/qw` | Aracın (`base_link`) dünya pozu |
| `gt_x`, `gt_y`, `gt_z` | Kapı merkezinin kameradaki gerçek konumu (m) |
| `gt_dist_m` | Kamera–kapı merkezi gerçek mesafesi (m) |
| `gt_bearing_deg` | Kapı merkezinin görüş eksenine göre yatay açısı (+ sağ) |
| `gt_yaw_deg` | Kapının kameraya göre gerçek yaw'ı (0: tam karşıdan) |
| `gt_rvec_x/y/z` | Gerçek `R_cam_gate`, rotation vector (rad) |

### PnP tahmini ve hatalar

| Sütun | Açıklama |
|---|---|
| `pnp_ok` | 1: PnP sonuç verdi, 0: veremedi |
| `est_*` | Tahmin; `gt_*` ile aynı tanım |
| `reproj_rmse_px` | Reprojection hatası, RMS (piksel). Büyükse geometri ile bbox uyuşmuyor |
| `err_x`, `err_y`, `err_z` | `est − gt` (m) |
| `err_center_m` | Merkez hatasının normu (m) |
| `err_yaw_deg` | `est_yaw − gt_yaw`, [−180, 180] |
| `err_rot_deg` | `R_est` ile `R_gt` arasındaki toplam açı farkı (derece) |

`est_*` ve `err_*` sütunları kayıt anındaki config ile hesaplanmıştır. Config değiştikten
sonra doğru karşılaştırma için PnP'yi ham bbox'larla tekrar çözün
(`utils/gate_pnp_dataset.replay_pnp`).

## JSON metadata

| Anahtar | İçerik |
|---|---|
| `camera` | `K` (3×3), `D`, `distortion_model`, `width`, `height` |
| `gate_parts` | Kayıt anındaki parça config'i (isim, ofset, boyut) |
| `parameters` | `min_confidence`, `edge_margin_px`, kapı dünya pozu, mesh ofseti, `max_gt_dt_s`, PnP yöntemi |
| `T_base_cam` | `base_link` → kamera optical dönüşümü (4×4) |
| `T_world_gate` | Kapı çerçevesinin dünya pozu (4×4) |
| `frames` | Çerçeve tanımları |
| `columns` | Sütun açıklamaları |
| `summary` | Satır sayısı, PnP başarı sayısı, medyan/p90 hatalar |

## Ground truth nasıl hesaplanıyor

```
T_world_cam  = T_world_base (/odom, Gazebo OdometryPublisher)  ·  T_base_cam (TF, URDF)
T_world_gate = kapı model pozu (world dosyası)  ·  [mesh orijininden kapı merkezine ofset, eksen dönüşümü]
T_cam_gate   = T_world_cam⁻¹ · T_world_gate
```

- Kapı modeli (`robosub_gate`): pozu `-5 3.25 -1.67`, yaw 0.2 (`robosub_2026.world`;
  `gz model -m robosub_gate -p` ile doğrulandı).
- Mesh orijini kapının en alt noktası; kapı merkezi 0.762 m yukarıda.
- Mesh eksenleri X geçiş yönü, Y sol, Z yukarı; kapı çerçevesine dönüşüm
  `gate_pnp_recorder.R_MODEL_GATE`.
- Başka bir world kullanılacaksa recorder ve sweep'te `gate_world_pose` parametresi
  güncellenmeli.
