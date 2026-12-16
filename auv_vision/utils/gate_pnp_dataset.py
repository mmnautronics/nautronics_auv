#!/usr/bin/env python3
"""
gate_pnp_recorder CSV kayıtlarını okuma, PnP'yi offline tekrar çalıştırma ve hata ölçme.

ROS gerektirmez (numpy, scipy, opencv yeterli). Hem pytest'ler hem de komut satırı raporu
bunu kullanır:

    python3 -m utils.gate_pnp_dataset ~/gate_pnp_logs/gate_pnp_20261216_202021.csv

Her CSV'nin yanında aynı isimde bir .json (kamera K/D, kayıt anındaki parça config'i) bulunur.
"""
import csv
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

from utils.estimation_helper import part_corners_3d, solve_gate_pnp

# Raporlarda kullanılan mesafe aralıkları (m)
DISTANCE_BUCKETS = [(0.0, 4.0), (4.0, 6.0), (6.0, 8.0), (8.0, 12.0)]

_TEXT_COLUMNS = {'parts_used'}


def load_dataset(csv_path):
    """CSV + yanındaki JSON metadata. Sayısal sütunlar float'a, boş hücreler None'a çevrilir."""
    meta_path = os.path.splitext(csv_path)[0] + '.json'
    with open(meta_path) as f:
        meta = json.load(f)
    rows = []
    with open(csv_path, newline='') as f:
        for raw in csv.DictReader(f):
            row = {}
            for key, value in raw.items():
                if key in _TEXT_COLUMNS:
                    row[key] = value
                elif value in ('', None):
                    row[key] = None
                else:
                    row[key] = float(value)
            rows.append(row)
    return rows, meta


def camera_from_meta(meta):
    return (np.array(meta['camera']['K'], dtype=np.float64),
            np.array(meta['camera']['D'], dtype=np.float64))


def parts_by_name(parts):
    """GATE_PARTS_REGISTRY (dict) ya da JSON'daki gate_parts (liste) -> {isim: parça}."""
    values = parts.values() if isinstance(parts, dict) else parts
    return {p['name']: p for p in values}


def used_parts(row, part_names):
    return [n for n in part_names if row.get(f'{n}_used') == 1.0]


def bbox_corners(row, name):
    cx, cy = row[f'{name}_cx'], row[f'{name}_cy']
    w, h = row[f'{name}_w'], row[f'{name}_h']
    return np.array([[cx - w / 2, cy - h / 2], [cx + w / 2, cy - h / 2],
                     [cx + w / 2, cy + h / 2], [cx - w / 2, cy + h / 2]], dtype=np.float64)


def replay_pnp(row, parts, K, D):
    """
    Satırdaki ham bbox'larla PnP'yi verilen parça geometrisiyle tekrar çözer.

    Kayıttaki '_used' bayrakları kullanılır (kenar kontrolü kayıt anında yapıldı).
    Dönüş: (center_cam, R_cam_gate) ya da None.
    """
    parts = parts_by_name(parts)
    names = used_parts(row, parts)
    if not names:
        return None
    obj = np.vstack([part_corners_3d(parts[n]) for n in names])
    img = np.vstack([bbox_corners(row, n) for n in names])
    return solve_gate_pnp(K, D, obj, img)


def ground_truth(row):
    center = np.array([row['gt_x'], row['gt_y'], row['gt_z']])
    R = Rotation.from_rotvec([row['gt_rvec_x'], row['gt_rvec_y'], row['gt_rvec_z']]).as_matrix()
    return center, R


def relative_yaw_deg(R):
    """Kapı geçiş yönünün kamerada yatay açısı; 0 = tam karşıdan (recorder ile aynı tanım)."""
    return math.degrees(math.atan2(R[0, 2], R[2, 2]))


def pose_errors(est, gt):
    """(merkez hatası m, |yaw hatası| derece)."""
    (c_est, R_est), (c_gt, R_gt) = est, gt
    yaw = (relative_yaw_deg(R_est) - relative_yaw_deg(R_gt) + 180.0) % 360.0 - 180.0
    return float(np.linalg.norm(c_est - c_gt)), abs(yaw)


def evaluate(rows, parts, K, D):
    """Tüm satırları verilen geometriyle tekrar çözüp hata istatistiklerini döndürür."""
    dist, err_c, err_y, n_parts = [], [], [], []
    failed = 0
    names = list(parts_by_name(parts))
    for row in rows:
        est = replay_pnp(row, parts, K, D)
        if est is None:
            failed += 1
            continue
        c, y = pose_errors(est, ground_truth(row))
        dist.append(row['gt_dist_m'])
        err_c.append(c)
        err_y.append(y)
        n_parts.append(len(used_parts(row, names)))
    dist, err_c, err_y, n_parts = map(np.array, (dist, err_c, err_y, n_parts))

    def stats(mask):
        if not mask.any():
            return None
        return {'n': int(mask.sum()),
                'center_median_m': float(np.median(err_c[mask])),
                'center_p90_m': float(np.percentile(err_c[mask], 90)),
                'yaw_median_deg': float(np.median(err_y[mask])),
                'yaw_p90_deg': float(np.percentile(err_y[mask], 90))}

    everything = np.ones(len(dist), dtype=bool)
    return {
        'rows': len(rows),
        'pnp_failed': failed,
        'all': stats(everything),
        'by_distance': {f'{lo:g}-{hi:g} m': stats((dist >= lo) & (dist < hi))
                        for lo, hi in DISTANCE_BUCKETS},
        'by_parts': {f'{k} parça': stats(n_parts == k) for k in range(1, len(names) + 1)},
    }


def format_report(result, title=''):
    lines = [title] if title else []
    lines.append(f"satır: {result['rows']}  PnP başarısız: {result['pnp_failed']}")
    header = (f"{'':>10}  {'n':>5}  {'merkez med':>10}  {'merkez p90':>10}  "
              f"{'yaw med':>8}  {'yaw p90':>8}")

    def line(label, s):
        if s is None:
            return None
        return (f"{label:>10}  {s['n']:>5}  {s['center_median_m']:>9.3f}m  "
                f"{s['center_p90_m']:>9.3f}m  {s['yaw_median_deg']:>7.1f}°  "
                f"{s['yaw_p90_deg']:>7.1f}°")

    lines.append(header)
    lines.append(line('tümü', result['all']))
    for group in ('by_distance', 'by_parts'):
        lines += [ln for ln in (line(k, v) for k, v in result[group].items()) if ln]
    return '\n'.join(lines)


def main(argv=None):
    from auv_vision.gate_detect_config import GATE_PARTS_REGISTRY

    paths = (argv if argv is not None else sys.argv[1:])
    if not paths:
        print(__doc__)
        return 1
    for path in paths:
        rows, meta = load_dataset(path)
        K, D = camera_from_meta(meta)
        print(format_report(evaluate(rows, meta['gate_parts'], K, D),
                            f'== {os.path.basename(path)} | kayıt anındaki config'))
        print(format_report(evaluate(rows, GATE_PARTS_REGISTRY, K, D),
                            f'== {os.path.basename(path)} | şu anki gate_detect_config'))
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
