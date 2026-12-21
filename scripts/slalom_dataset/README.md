# Slalom borusu veri seti (otomatik etiketli, Gazebo)

`generate_slalom_dataset.py`, Gazebo'da slalom borularını rastgele yerlere ve açılara koyar. Kamerayı da rastgele pozlara götürür. Boruların gerçek konumu bilindiği için her kare kutularıyla birlikte otomatik etiketlenir. Çıktı doğrudan YOLO (ultralytics) formatındadır.

## Sınıflar

| id | ad          | gerçek boru                         |
|----|-------------|-------------------------------------|
| 0  | `red_pipe`  | ortadaki kırmızı boru (her sette 1) |
| 1  | `white_pipe`| yan beyaz borular (her sette 2)     |

## Klasör yapısı

```
slalom_dataset/
  data.yaml               ultralytics veri tanımı (path, train, val, names)
  images/train/*.jpg      eğitim görüntüleri (640x480)
  images/val/*.jpg        doğrulama görüntüleri
  labels/train/*.txt      YOLO etiketleri: "cls xc yc w h" (0-1 normalize)
  labels/val/*.txt
  preview/*.jpg           kutuları çizilmiş örnekler (göz kontrolü için)
  meta.jsonl              her kare için kamera pozu, augment parametreleri, kutu, mesafe
  stats.json              sınıf sayıları, mesafe dağılımı
  generator_world.sdf     üretimde kullanılan dünya
  gz_sim.log              Gazebo çıktısı
```

Dosya adı `L<yerleşim>_<kare>.jpg` biçimindedir. Aynı yerleşimin bütün kareleri aynı bölmeye düşer (`layout % 7 == 0` olanlar val'e). Böylece doğrulama setindeki parkur dizilimleri eğitimde hiç görülmemiş olur.

Boş etiket dosyası, o karede boru olmadığı anlamına gelir. Bunlar negatif örnektir ve bilerek tutulur.

## Nasıl üretiliyor

1. **Dünya:** `robosub_2026.world` kopyalanır. Sabit slalom modeli çıkarılır. Yerine 9 ayrı boru modeli (`pipe_0..8`, 0.9 m boy, 1/2" çap) ve sabit bir `datacam` RGB-D kamerası eklenir. HFOV 1.2 rad ve 640x480 çözünürlükle araçtaki RealSense'e eşdeğerdir. Gazebo başsız (`-s --headless-rendering`) çalışır.
2. **Rastgele parkur:** Her parkur için şunlar rastgele seçilir:
   - parkur yönü 0-360°, havuz içinde rastgele başlangıç noktası;
   - set yarı genişliği 0.9-1.7 m, setler arası 1.0-2.6 m;
   - setlerin yanal zikzağı ±1 m, kırmızının merkezden kayması ±0.15 m;
   - her borunun alt yüksekliği ayrı ayrı (zemin ile -1.0 m arası).
3. **Rastgele kamera:** Hedef olarak tek boru (%55), bir set (%35) ya da parkurun genel bölgesi (%10) seçilir. Mesafe log-uniform 0.4-9 m arasıdır.
   - %70 parkurun önünden, %30 her yönden bakılır.
   - Derinlik -1.9 ile -0.3 m arasındadır; hedefe ±15° yaw sapması, küçük pitch ve roll eklenir.
   - Her parkurdan `--per-layout` (12) kare alınır.
4. **Etiket:** Her borunun ekseni üzerinde 80 nokta kameraya yansıtılır. Her noktanın görünürlüğü Gazebo'nun derinlik görüntüsüyle karşılaştırılarak kontrol edilir. Böylece başka boru veya nesne arkasında kalan kısımlar kutuya girmez.
   - Kutu, görünen noktaların sınırı artı boru yarıçapının piksel karşılığıdır.
   - Yüksekliği 8 pikselden küçük kutular atılır.
   - Kadrajdan taşan borular kırpılmış kutuyla etiketlenir.
5. **Su altı augment (%80 kare):** Derinliğe bağlı saçılma modeli uygulanır: `I = J·e^(-βd) + B·(1-e^(-βd))`.
   - β kanal başınadır; kırmızı en hızlı söner, bu yüzden uzaktaki kırmızı boru koyulaşır.
   - Ek olarak parlaklık, gamma, bulanıklık ve sensör gürültüsü eklenir.
   - Sudan dolayı görünmez hale gelen borular (yeşil kanal geçirgenliği < 0.08) etiketten çıkarılır. Böylece model "görünmeyen şeyi bil" diye cezalandırılmaz.
   - Kalan %20 kare ham simülasyon görüntüsüdür.

## Çalıştırma

ROS ve workspace kaynaklı bir terminalde:

```bash
python3 scripts/slalom_dataset/generate_slalom_dataset.py \
  --world ~/nautronics_ws/install/auv_description/share/auv_description/worlds/robosub_2026.world \
  --out ~/Desktop/slalom_dataset --frames 4000 --seed 7
```

Hız yaklaşık 9 kare/s'dir (4000 kare ≈ 8 dk). Başka bir Gazebo açıksa önce kapatın, çünkü aynı dünya adını kullanır.

| argüman | varsayılan | anlamı |
|---|---|---|
| `--frames` | 4000 | toplam kare |
| `--per-layout` | 12 | bir parkurdan alınan kare |
| `--val-every` | 7 | her N. parkur doğrulamaya |
| `--aug-prob` | 0.8 | su altı augment olasılığı |
| `--min-contrast` | 0.08 | bu geçirgenliğin altındaki borular etiketlenmez |
| `--previews` | 200 | çizimli önizleme sayısı |
| `--seed` | 0 | tekrarlanabilirlik |
| `--overwrite` | - | çıktı klasörü varsa sil |

## Eğitim

```bash
yolo detect train data=~/Desktop/slalom_dataset/data.yaml model=yolov8n.pt imgsz=640 epochs=80 batch=16
```

Borular ince ve uzun nesnelerdir (uzakta 3-5 px genişlik). Bu yüzden `imgsz` 640'ın altına indirilmemeli. Mozaik ve renk (hsv) augment'leri açık kalabilir. `fliplr` sorun değildir; `flipud` kapalı kalmalıdır.

Eğitilen model `auv_vision` slalom düğümünde `detector: yolo` ile kullanılır. Model sadece 2D kutu verir; mesafe, haritalama ve katmanlama mevcut hattın aynısıdır.

## Bilinen sınırlar

- Görüntüler simülasyondur. Gerçek havuz için birkaç yüz gerçek kare ile ince ayar (fine-tune) şiddetle önerilir.
- Boru malzemesi düz renktir; gerçek PVC'deki parlama ve yansıma yoktur.
- Havuzdaki diğer görev nesneleri (kapı, torpido panosu vb.) arka planda görünebilir. Bunlar etiketlenmez, yani doğal negatif örnektirler.
