#!/usr/bin/env python3
"""Seyir (dead reckoning) testi: modelin hizini 10 dakika boyunca konuma cevirir.

Ayni yonelim (roll, pitch, yaw IMU'dan) ile iki yol hesaplanir:
  - DVL hizi ile    -> referans yol
  - model hizi ile  -> DVL'siz yol
Aradaki fark, DVL yerine modeli kullaninca konumun ne kadar kaydigidir.
Ayrica her 60 s'de bir sifirlanarak "dakikada kac metre kayiyor" olculur.

Kullanim (egitimden sonra):
  python3 drift_test.py kayit6
"""

import argparse
import json
import os

import numpy as np
import pandas as pd


def rot(roll, pitch, yaw):
    """Govde (FLU) -> dunya. R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch),
                              np.cos(yaw), np.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def integrate(d, vel, idx):
    """idx satirlarinda hiz * dt toplanir (dunya cercevesinde)."""
    p = np.zeros(3)
    path = [p.copy()]
    for k, i in enumerate(idx):
        p = p + rot(d.roll[i], d.pitch[i], d.yaw[i]) @ vel[k] * d.dt[i]
        path.append(p.copy())
    return np.array(path)


def main():
    import torch
    import torch.nn as nn

    ap = argparse.ArgumentParser()
    ap.add_argument('record')
    ap.add_argument('--data', default='~/dvl_data')
    ap.add_argument('--model', default='~/dvl_data/model')
    ap.add_argument('--reset', type=float, default=60.0, help='kisa test araligi [s]')
    a = ap.parse_args()
    mdir = os.path.expanduser(a.model)
    cfg = json.load(open(os.path.join(mdir, 'dvl_model.json')))
    d = pd.read_csv(os.path.join(os.path.expanduser(a.data), a.record + '.csv'))
    if 'yaw' not in d.columns:
        raise SystemExit("CSV'de yaw yok: bag_to_csv'yi guncelleyip kaydi yeniden cevirin.")
    d = d[d.valid == 1].reset_index(drop=True)

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            self.gru = nn.GRU(len(cfg['inputs']), cfg['hidden'], num_layers=2,
                              batch_first=True, dropout=0.1)
            self.head = nn.Sequential(nn.Linear(cfg['hidden'], cfg['hidden']), nn.ReLU(),
                                      nn.Linear(cfg['hidden'], 3))

        def forward(self, x):
            h, _ = self.gru(x)
            return self.head(h[:, -1])

    net = Net()
    net.load_state_dict(torch.load(os.path.join(mdir, 'dvl_model.pt'), map_location='cpu'))
    net.eval()

    w = cfg['window']
    x = ((d[cfg['inputs']].values - np.array(cfg['mean'])) / np.array(cfg['std'])).astype(
        np.float32)
    cuts = np.where(np.diff(d.t.values) > 0.3)[0] + 1
    idx = [i for s, e in zip(np.r_[0, cuts], np.r_[cuts, len(d)]) for i in range(s + w - 1, e)]
    xs = np.stack([x[i - w + 1:i + 1] for i in idx])
    with torch.no_grad():
        pred = net(torch.tensor(xs)).numpy()
    true = d[['u', 'v', 'w']].values[idx]

    # 1) Tum kayit boyunca tek seferde
    pd_ = integrate(d, true, idx)
    pm = integrate(d, pred, idx)
    err = np.linalg.norm((pm - pd_)[:, :2], axis=1)          # yatay hata
    dist = np.sum(np.linalg.norm(np.diff(pd_[:, :2], axis=0), axis=1))
    dur = d.dt.values[idx].sum()
    print(f'{a.record}: {dur / 60:.1f} dk, DVL ile alinan yol {dist:.0f} m')
    print(f'  tum kayit: son yatay hata {err[-1]:.2f} m, en buyuk {err.max():.2f} m, '
          f'yolun %{100 * err[-1] / dist:.1f}i; '
          f'derinlik hatasi {abs(pm[-1, 2] - pd_[-1, 2]):.2f} m')

    # 2) Her `reset` saniyede sifirlayarak
    t = np.cumsum(d.dt.values[idx])
    ends = []
    for t0 in np.arange(0, t[-1] - a.reset + 1e-6, a.reset):
        sel = np.where((t > t0) & (t <= t0 + a.reset))[0]
        sel_idx = [idx[k] for k in sel]
        e = integrate(d, pred[sel], sel_idx)[-1] - integrate(d, true[sel], sel_idx)[-1]
        ends.append(np.linalg.norm(e[:2]))
    if ends:
        print(f'  {a.reset:.0f} s araliklarla ({len(ends)} aralik): yatay hata ortalama '
              f'{np.mean(ends):.2f} m, en buyuk {np.max(ends):.2f} m')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(13, 5.5))
        ax[0].plot(pd_[:, 0], pd_[:, 1], label='DVL', lw=1.2)
        ax[0].plot(pm[:, 0], pm[:, 1], label='model', lw=1.0)
        ax[0].plot(0, 0, 'ko')
        ax[0].set_aspect('equal')
        ax[0].set_xlabel('x [m]')
        ax[0].set_ylabel('y [m]')
        ax[0].legend()
        ax[0].grid(alpha=0.3)
        ax[1].plot(np.r_[0, t], err)
        ax[1].set_xlabel('zaman [s]')
        ax[1].set_ylabel('yatay konum hatasi [m]')
        ax[1].grid(alpha=0.3)
        fig.tight_layout()
        out = os.path.join(mdir, f'drift_{a.record}.png')
        fig.savefig(out, dpi=110)
        print(f'  grafik: {out}')
    except ImportError:
        pass


if __name__ == '__main__':
    main()
