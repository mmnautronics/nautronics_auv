"""
Simde kaydedilen YOLO tespitleri + ground truth ile kapı PnP doğruluk testleri.

Veri: gate_pnp_recorder'ın yazdığı CSV + JSON çiftleri.
  * Varsayılan: test/data/*.csv (repodaki örnek kayıt)
  * Kendi kaydın:
      GATE_PNP_CSV=~/gate_pnp_logs/gate_pnp_X.csv \
          python3 -m pytest test/test_gate_pnp_dataset.py -s
    (virgülle birden fazla dosya ya da bir klasör verilebilir)

Testler PnP'yi CSV'deki ham bbox'larla şu anki gate_detect_config üzerinden tekrar çözer.
Yani config ya da estimation_helper değiştiğinde aynı veriyle önce/sonra karşılaştırılabilir.
-s ile çalıştırınca mesafe ve parça sayısına göre hata tablosu basılır.
"""
import glob
import os

import numpy as np
import pytest

from auv_vision.gate_detect_config import GATE_PARTS_REGISTRY
from utils.gate_pnp_dataset import (
    camera_from_meta,
    evaluate,
    format_report,
    ground_truth,
    load_dataset,
    replay_pnp,
)

DATA_DIR = os.path.join(os.path.dirname(__file__), 'data')

# Hedef doğruluk (kamera çerçevesinde, tüm kayıt üzerinde). Ekip kararıyla güncellenir.
MAX_CENTER_MEDIAN_M = 0.25
MAX_CENTER_P90_M = 0.60
MAX_YAW_MEDIAN_DEG = 5.0
MAX_YAW_P90_DEG = 15.0


def dataset_paths():
    env = os.environ.get('GATE_PNP_CSV')
    if not env:
        return sorted(glob.glob(os.path.join(DATA_DIR, '*.csv')))
    paths = []
    for item in env.split(','):
        item = os.path.expanduser(item.strip())
        paths += sorted(glob.glob(os.path.join(item, '*.csv'))) if os.path.isdir(item) else [item]
    return paths


PATHS = dataset_paths()


@pytest.fixture(scope='module', params=PATHS, ids=[os.path.basename(p) for p in PATHS])
def dataset(request):
    rows, meta = load_dataset(request.param)
    K, D = camera_from_meta(meta)
    return {'name': os.path.basename(request.param), 'rows': rows, 'meta': meta, 'K': K, 'D': D}


def test_dataset_not_empty(dataset):
    assert len(dataset['rows']) > 0, 'CSV boş: kapı hiç görülmemiş'


def test_ground_truth_is_sane(dataset):
    """Ground truth zaman eşlemesi ve geometri makul olmalı (kayıt hatası yakalamak için)."""
    for row in dataset['rows']:
        assert abs(row['gt_dt_s']) <= dataset['meta']['parameters']['max_gt_dt_s']
        center, R = ground_truth(row)
        assert center[2] > 0, 'kapı kameranın arkasında görünüyor: frame/TF hatası'
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-6)


def test_replay_reproduces_recorded_estimate(dataset):
    """
    Kayıt anındaki config ile tekrar çözünce recorder'ın tahmini birebir çıkmalı.

    Bu geçmezse CSV ile kod arasında bir tutarsızlık var (sütun, köşe sırası, K/D...).
    """
    K, D, parts = dataset['K'], dataset['D'], dataset['meta']['gate_parts']
    checked = 0
    for row in dataset['rows']:
        if row['pnp_ok'] != 1.0:
            continue
        center, _ = replay_pnp(row, parts, K, D)
        recorded = np.array([row['est_x'], row['est_y'], row['est_z']])
        np.testing.assert_allclose(center, recorded, rtol=1e-4, atol=1e-4)
        checked += 1
    assert checked > 0


def test_accuracy_with_current_config(dataset):
    """Şu anki gate_detect_config ile PnP doğruluğu hedefleri tutmalı."""
    result = evaluate(dataset['rows'], GATE_PARTS_REGISTRY, dataset['K'], dataset['D'])
    print('\n' + format_report(result, f"== {dataset['name']} | şu anki gate_detect_config"))
    s = result['all']
    assert s is not None, 'PnP hiçbir satırda çözülemedi'
    failures = []
    if s['center_median_m'] > MAX_CENTER_MEDIAN_M:
        failures.append(f"merkez medyan {s['center_median_m']:.3f} > {MAX_CENTER_MEDIAN_M} m")
    if s['center_p90_m'] > MAX_CENTER_P90_M:
        failures.append(f"merkez p90 {s['center_p90_m']:.3f} > {MAX_CENTER_P90_M} m")
    if s['yaw_median_deg'] > MAX_YAW_MEDIAN_DEG:
        failures.append(f"yaw medyan {s['yaw_median_deg']:.1f} > {MAX_YAW_MEDIAN_DEG}°")
    if s['yaw_p90_deg'] > MAX_YAW_P90_DEG:
        failures.append(f"yaw p90 {s['yaw_p90_deg']:.1f} > {MAX_YAW_P90_DEG}°")
    assert not failures, '; '.join(failures)
