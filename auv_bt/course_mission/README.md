# Kapı + slalom görevi (course_mission)

Kapı görevini ve slalom görevini tek ağaçta art arda yapar. İki görevin behaviour'ları aynen
kullanılır (`gate_mission_bt.gate_steps`, `slalom_mission_bt.slalom_steps`); bu paket yalnızca
onları bağlar.

## Akış

```
Görev süresi (900 s)
└─ Kapı + slalom
   ├─ Hazırlık                EKF → YOLO + gate node active → ALT_HOLD + arm → RC → dalış
   ├─ Kapı                    ara → yaklaş → hassaslaştır → geç   (gate_mission ile aynı)
   ├─ Kapıdan slaloma geçiş   gate node + YOLO inactive
   │                          → slalom algılayıcıya rota ipucu = kapıdan geçiş yönü
   │                          → slalom_layer_detector active
   │                          → (transit_dist > 0 ise) ileri git → slalom derinliği
   ├─ Slalom                  ara → ±scan_deg tara → yaklaş → geç   (slalom_mission ile aynı)
   └─ Bitir                   hareketi durdur, slalom algılamayı kapat
```

`side` tek parametredir ve iki göreve birden gider: kapıda `survey` seçildiyse slalomda da kırmızı
sağda kalır.

## Parametreler

`config/course_mission.yaml`. Ortak olanlar (`side`, `vehicle_mode`, topic ve servis adları,
`tick_hz`) en üstte; göreve özel olanlar `gate.*` ve `slalom.*` altında, adları tek başına
görevlerdeki ile aynı (`gate.approach_dist`, `slalom.scan_deg` ...). Verilmeyen her şey
`gate_mission_bt.DEFAULTS` / `slalom_mission_bt.DEFAULTS` değerini alır.

| Parametre | Varsayılan | |
|---|---|---|
| `side` | survey | iki görevde aynı taraf |
| `transit_dist` | 0.0 | kapıdan sonra slalomu aramadan önce düz ileri gitme (m) |
| `slalom.scan_deg` | 40 | kilitlenince rota yönünün sağına/soluna bakma açısı |
| `mission_timeout_s` | 900 | tüm görev |

## Çalıştırma

```
colcon build --packages-select auv_interfaces auv_description auv_vision auv_bt auv_bringup
ros2 launch auv_bringup course_mission_sim.launch.py side:=survey
```

Araç kapının önünde (-9, 5) doğar. Hat: `gate_estimation.launch.py` (EKF burada) +
`slalom_perception.launch.py` (EKF'siz) + path_follower + rc_output + pixhawk_bridge2. Araçta:

```
ros2 launch auv_bringup course_mission.launch.py use_sim_time:=false mavlink_url:=/dev/ttyACM0 \
  image_topic:=<kapı kamerası> camera_info_topic:=<kapı camera_info>
```

Kapı ve slalom ayrı YOLO düğümleri kullanır: `universal_yolo_node` kapı modeliyle ön kamerada,
`slalom_yolo_node` slalom modeliyle (`slalom_model`, `slalom_conf`) RealSense'te. Her biri yalnızca
kendi aşamasında aktiftir.

## Neden tarama ve rota ipucu var

Kapıdan çıkınca slalomun ilk seti genelde kadrajın dışında kalır (simde ~-42°, kamera ±34°).
Tarama olmadan araç ikinci sete kilitlenip ilk setin beyazına çarpıyordu. Rota ipucu olmadan da
arama sırasında arkadaki kapının kırmızısı görülüp rota ters yönde başlatılabiliyordu.
