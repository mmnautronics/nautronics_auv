# Simde ölçülen sonuçlar ve bulgular

Ortam: `robosub_2026.world`, model `best.pt`, ön kamera 640×480 (HFOV 60°, sim lens
distortion açık). Örnek kayıt: `test/data/gate_pnp_sim_sample.csv`, `gate_teleport_sweep`
ile 40 rastgele poz (2–10 m, ±50°), 1016 kare.

## 1. Model sınıf numaraları config ile uyuşmuyordu (düzeltildi)

Model sınıf adlarını `"0"`–`"4"` olarak veriyor; node bunları `gate_detect_config`
anahtarlarıyla eşliyor. Sıralama farklıydı. 30 ışınlama pozunda 4209 tespit, ground truth
izdüşümüyle IoU üzerinden eşleştirildi:

| Model sınıfı | Gerçek parça | Eski config'te |
|---|---|---|
| 0 | gate_left_leg | gate_left_leg ✓ |
| 1 | gate_survey_img | gate_right_leg ✗ |
| 2 | gate_divider | gate_divider ✓ |
| 3 | gate_sar_img | gate_survey_img ✗ |
| 4 | gate_right_leg | gate_sar_img ✗ |

`gate_detect_config.py` anahtarları modelin sıralamasına göre yeniden düzenlendi (parça
ölçüleri değişmedi). **Model yeniden eğitilirse bu sıralama tekrar kontrol edilmeli**:
`data.yaml`'daki sınıf sırası config anahtarlarıyla aynı olmalı.

## 2. Config ölçüleri sim kapısıyla uyuşmuyor (açık karar)

Şu anki config ile (örnek kayıt):

| | n | Merkez medyan | Merkez p90 | Yaw medyan | Yaw p90 |
|---|---|---|---|---|---|
| Tümü | 1016 | 0.341 m | 0.888 m | 8.6° | 24.7° |
| 0–4 m | 329 | 0.214 m | 1.537 m | 8.6° | 35.3° |
| 4–6 m | 470 | 0.266 m | 0.582 m | 8.0° | 18.5° |
| 6–8 m | 127 | 0.681 m | 0.887 m | 9.0° | 21.2° |
| 8–12 m | 90 | 0.911 m | 0.968 m | 8.5° | 9.6° |

Reprojection hatasının medyanı 8.3 px; parça sayısı arttıkça hata büyüyor (5 parçada
merkez medyan 0.56 m, yaw 12°). Bu, parçaların birbirine göre konumlarının yanlış
tanımlandığını gösteriyor.

YOLO bbox'ları ground truth izdüşümüyle parça parça karşılaştırıldı (medyan):

| Parça | bbox genişlik / beklenen | bbox yükseklik / beklenen | Merkez kayması |
|---|---|---|---|
| gate_left_leg | 1.77 | **0.81** | dx −4.7 px (dışa) |
| gate_survey_img | 1.06 | 1.03 | **dy −6.2 px** (yukarı) |
| gate_divider | 1.58 | 0.99 | — |
| gate_sar_img | 1.03 | 1.04 | **dy −6.2 px** (yukarı) |
| gate_right_leg | 2.30 | **0.82** | dx +3.5 px (dışa) |

Kapı mesh'inden (`auv_description/models/robosub_gate/meshes/gate.dae`) ölçülen değerler
bunu açıklıyor:

| | Config | Sim mesh |
|---|---|---|
| Bacak yüksekliği (YOLO'nun gördüğü renkli bölüm) | 1.524 m | 1.22 m (z 0.152–1.372) |
| Bacak merkezi, yatay | ±1.486 m | ±1.524 m |
| Resim merkezi, kapı merkezinin üstünde | 0.55 m | 0.594 m |
| Ayırıcı | 0.61 m, merkezin 0.457 m üstü | aynı ✓ |
| Kapı merkezi (bacak ortası), mesh orijininin üstünde | — | 0.762 m |

Aynı kayıt, sadece bu üç değer değiştirilerek offline tekrar çözüldü:

| Geometri | Merkez medyan / p90 | Yaw medyan / p90 |
|---|---|---|
| Şu anki config | 0.34 / 0.89 m | 8.6 / 24.7° |
| Sim mesh ölçüleri | **0.13 / 0.33 m** | **1.0 / 4.3°** |

Karar verilmesi gereken: config'teki ölçüler gerçek yarışma kapısına göreyse sim için ayrı
bir config kullanılmalı; sim mesh'i yanlışsa mesh düzeltilmeli. Config bu yüzden
değiştirilmedi ve `test_accuracy_with_current_config` şu an kırmızı.

## 3. Doğrulanan noktalar

- `/odom` aracın dünya pozunu veriyor (ilk poz x=−8.98, y=5.0: spawn noktası).
- Kapının Gazebo'daki pozu world dosyasıyla aynı (`gz model -m robosub_gate -p`).
- Kamera frame'i `front_camera_optical_frame`; montaj TF'i `base_link`'ten 0.177 m ileri,
  optical dönüşüm doğru.
- Sim kamerası lens distortion uyguluyor ve aynı katsayıları `camera_info.d`'de yayınlıyor;
  node'un `D`'yi `camera_info`'dan alması doğru.
- Ground truth zinciri bağımsız kontrol edildi: spawn noktasında tespit edilen sol resmin
  bbox'ı (472, 280, 44×47 px) ground truth izdüşümüyle (471, 287, 42×47 px) eşleşiyor; 7 px
  dikey fark yukarıdaki resim ofseti farkıyla tutarlı.
- Kayıt anındaki config ile CSV'den tekrar çözülen PnP, recorder'ın tahminini birebir
  veriyor (`test_replay_reproduces_recorded_estimate`).

## 4. Bilinen sınırlamalar ve açık işler

- **Eksene hizalı bbox.** YOLO kutusu açılı bakışta parçanın gerçek köşelerine denk gelmez.
  İnce parçalarda (bacak, ayırıcı) genişlik 1.6–2.3 kat şişik çıkıyor. Keypoint/OBB modeli
  ya da ince parçalarda sadece dikey kenarları kullanmak düşünülebilir.
- **Kovaryans.** `gate_estimation_node` şu an sabit bir yer tutucu kovaryans kullanıyor
  (`PLACEHOLDER_COV_CAM`). Plan: `cov = σ²(JᵀJ)⁻¹`, J = `cv2.projectPoints` Jacobian'ının
  ilk 6 sütunu, σ parça bazlı `sigma_px`. Recorder'ın `reproj_rmse_px` sütunu σ'yı veriden
  tahmin etmek için kullanılabilir.
- **Filtre.** `/gate/pose` her karenin ham ölçümü. Plan: odom'da sabit nokta KF'si
  (ölçüm gürültüsü = `cov_odom`, Mahalanobis ile outlier reddi) + yaw için açı filtresi.
- **Yön kontrolü.** `R_cam_gate[2, 2] > 0` (geçiş yönü kameradan uzağa) ve
  `center_cam[2] > 0` kontrolleri henüz yok.
- **IPPE ayna çözümü.** Uzakta düzlemsel PnP'nin iki çözümü yakınlaşabilir; yaw zıplarsa
  `cv2.solvePnPGeneric` ile iki çözümden reprojection hatası küçük olanı seçilmeli.
- **Lifecycle.** KF eklendiğinde gate node lifecycle'a çevrilmeli (`on_activate`'te KF
  sıfırlansın, BT yönetsin).
