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

## 5. Doğrulama adımları eklendi (gate_detections_20261216_204303, 576 kare)

Teknik çizime göre düzeltilmiş config (bacak ±1.524 m / 1.2192 m kılıf, resimler −0.6095 m)
ve `utils/estimation_helper.solve_gate_pose` ile:

1. **Arka bakış aynalama:** her karede ön ve arka (bbox köşeleri sol↔sağ) için çözülür,
   reprojection hatası küçük olan seçilir.
2. **IPPE + LM iyileştirme:** OpenCV IPPE çok parçalı dizilimde gürültüsüz veride bile
   ~3 px hata bırakıyor; `solvePnPRefineLM` ile düzeltiliyor.
3. **Reprojection kapısı:** RMS > `max_reproj_rmse_px` (10 px) olan çözüm yayınlanmaz.
4. **Leave-one-out:** ≥3 parçada hata büyükse her parça sırayla dışarıda bırakılır.
5. **En az `min_parts` (2) parça:** tek parçada yaw belirsiz (medyan 33°).

| (medyan / p90) | Ön: yayın | Ön: merkez | Ön: yaw | Arka: yayın | Arka: merkez | Arka: yaw |
|---|---|---|---|---|---|---|
| Eski config, eski algoritma | 246/246 | 0.328 / 0.975 m | 8.4 / 36.7° | 215/215 | 0.316 / 2.257 m | 10.0 / 86.5° |
| Yeni config, eski algoritma | 246/246 | 0.081 / 0.397 m | 1.0 / 36.7° | 215/215 | 0.433 / 1.236 m | 7.3 / 46.7° |
| Yeni config + 1–5 | 212/246 | **0.053 / 0.180 m** | **0.9 / 2.1°** | 210/215 | **0.066 / 0.204 m** | **0.7 / 2.7°** |

2 parçalı karelerdeki patlama (1.73 m medyan) ortadan kalktı: 37 karenin 20'si tutarlı
bulunup yayınlanıyor (0.047 m, 1.5°), geri kalanı reddediliyor. `min_confidence`'ı 0.1'den
0.4'e çıkarmak sonucu değiştirmedi.

Açık: kovaryans hâlâ sabit yer tutucu; KF eklenirken `rmse_px`, parça sayısı ve mesafeye
göre ölçeklenmeli (`solve_gate_pose` bunları döndürüyor).

## 6. Yeni model (best.pt, 18.12.2026) — gate_detections_20261218_223824, 558 kare

Aynı seed (1) ile aynı poz dizisi. Kayıtta araç pozda tutuldu (`hold_period_s` 0.2 s): taze
simde kontrolcü yokken araç pozitif yüzdüğü için ışınlandıktan sonra ~0.3 m/s yüzeye çıkıyordu.

Sınıf sırası config ile aynı (GT projeksiyonu ile bbox IoU > 0.3 eşleşmesi):
0 sol bacak, 1 survey, 2 divider, 3 sar, 4 sağ bacak. Bacaklarda %5–10 IoU < 0.3 (kenarda
kesilen / uzak bbox'lar), birkaç bacak–divider karışması var.

| | eski model (204303) | yeni model (223824) |
|---|---|---|
| tespit / boş kare | 1892 / 114 | 2005 / 105 |
| 5 parçalı kare | 138 | 245 |
| ön, yayın | 212/246 | 218/239 |
| ön, merkez medyan / p90 | 0.053 / 0.180 m | 0.052 / 0.131 m |
| ön, yaw medyan / p90 | 0.9 / 2.1° | 0.6 / 1.7° |
| arka, yayın | 210/215 | 205/212 |
| arka, merkez medyan / p90 | 0.066 / 0.204 m | 0.057 / 0.152 m |
| arka, yaw medyan / p90 | 0.7 / 2.7° | 0.5 / 1.4° |

(son algoritma: aynalama + LM + 10 px kapısı + leave-one-out + min 2 parça)

Yeni modelde mesafeye göre merkez hatası (medyan / p90): 1.5–4 m 0.029 / 0.090 m,
4–7 m 0.057 / 0.114 m, 7–10 m 0.094 / 0.187 m. 7 m üstünde karelerin ancak 111/201'i
yayınlanıyor (çoğu tespit yok ya da tek parça).
