#!/usr/bin/env python3
"""DVL hizini (u, v, w) DVL olmadan, diger sensorlerden tahmin eden modeli egitir.

Girdi: son WINDOW DVL adimi (8 Hz) boyunca IMU, roll/pitch, 8 itici PWM'i,
batarya gerilimi/akimi ve derinlik degisim hizi. Cikti: o anki u, v, w
(base_link, FLU). Model: 2 katmanli GRU. DVL'nin kendisi (altitude, valid) ve
mutlak derinlik girdi olarak KULLANILMAZ; arac DVL'siz de ayni girdileri uretir.

Kullanim:
  python3 train_dvl.py --train kayit1 kayit2 kayit4 kayit5 --val kayit3 --test kayit6
"""

import argparse
import json
import os

import numpy as np
import pandas as pd

INPUTS = (['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'roll', 'pitch']
          + [f'pwm{i}' for i in range(1, 9)]
          + ['voltage', 'current', 'z_rate'])
TARGETS = ['u', 'v', 'w']


def load(names, data_dir):
    frames = []
    for n in names:
        d = pd.read_csv(os.path.join(os.path.expanduser(data_dir), n + '.csv'))
        frames.append(d[d.valid == 1].reset_index(drop=True))
    return frames


def make_windows(frames, window, mean, std):
    """Her satir icin son `window` satirlik girdi penceresi. Pencere kayit
    sinirindan ya da 0.3 s'den uzun bosluktan (atilan satirlar) gecmez."""
    xs, ys = [], []
    for d in frames:
        x = ((d[INPUTS].values - mean) / std).astype(np.float32)
        y = d[TARGETS].values.astype(np.float32)
        t = d.t.values
        cuts = np.where(np.diff(t) > 0.3)[0] + 1
        for s, e in zip(np.r_[0, cuts], np.r_[cuts, len(t)]):
            for i in range(s + window - 1, e):
                xs.append(x[i - window + 1:i + 1])
                ys.append(y[i])
    return np.stack(xs), np.stack(ys)


def report(name, pred, true):
    rmse = np.sqrt(((pred - true) ** 2).mean(axis=0))
    base = np.sqrt((true ** 2).mean(axis=0))        # "hep 0 m/s" tahmini
    r2 = 1 - ((pred - true) ** 2).sum(axis=0) / ((true - true.mean(axis=0)) ** 2).sum(axis=0)
    print(f'{name:5s} ' + '  '.join(
        f'{a}: RMSE {rmse[k]:.3f} m/s (sifir tahmini {base[k]:.3f}), R2 {r2[k]:.2f}'
        for k, a in enumerate('uvw')))
    return rmse


def main():
    import torch
    import torch.nn as nn

    ap = argparse.ArgumentParser()
    ap.add_argument('--train', nargs='+', required=True)
    ap.add_argument('--val', nargs='+', required=True)
    ap.add_argument('--test', nargs='+', required=True)
    ap.add_argument('--data', default='~/dvl_data')
    ap.add_argument('--out', default='~/dvl_data/model')
    ap.add_argument('--window', type=int, default=16, help='gecmis adim sayisi (16 = 2 s)')
    ap.add_argument('--hidden', type=int, default=64)
    ap.add_argument('--epochs', type=int, default=80)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    np.random.seed(a.seed)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)

    train_f, val_f, test_f = load(a.train, a.data), load(a.val, a.data), load(a.test, a.data)
    allx = pd.concat(train_f)[INPUTS].values
    mean, std = allx.mean(axis=0), allx.std(axis=0) + 1e-6   # yalnizca egitim verisinden
    xtr, ytr = make_windows(train_f, a.window, mean, std)
    xva, yva = make_windows(val_f, a.window, mean, std)
    xte, yte = make_windows(test_f, a.window, mean, std)
    print(f'pencere: egitim {len(xtr)}, dogrulama {len(xva)}, test {len(xte)}')

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            self.gru = nn.GRU(len(INPUTS), a.hidden, num_layers=2, batch_first=True,
                              dropout=0.1)
            self.head = nn.Sequential(nn.Linear(a.hidden, a.hidden), nn.ReLU(),
                                      nn.Linear(a.hidden, 3))

        def forward(self, x):
            h, _ = self.gru(x)
            return self.head(h[:, -1])

    dev = 'cuda' if torch.cuda.is_available() else 'cpu'
    net = Net().to(dev)
    opt = torch.optim.Adam(net.parameters(), lr=1e-3, weight_decay=1e-5)
    sched = torch.optim.lr_scheduler.ReduceLROnPlateau(opt, factor=0.5, patience=4)
    T = lambda v: torch.tensor(v, device=dev)          # noqa: E731
    xtr_t, ytr_t, xva_t, yva_t = T(xtr), T(ytr), T(xva), T(yva)

    def predict(x):
        net.eval()
        with torch.no_grad():
            return torch.cat([net(T(x[i:i + 4096])) for i in range(0, len(x), 4096)]).cpu().numpy()

    best, best_state, wait = 1e9, None, 0
    for ep in range(a.epochs):
        net.train()
        perm = torch.randperm(len(xtr_t), device=dev)
        for i in range(0, len(perm), 256):
            b = perm[i:i + 256]
            loss = ((net(xtr_t[b]) - ytr_t[b]) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
        net.eval()
        with torch.no_grad():
            val = ((net(xva_t) - yva_t) ** 2).mean().item() ** 0.5
        sched.step(val)
        if val < best - 1e-5:
            best, wait = val, 0
            best_state = {k: v.clone() for k, v in net.state_dict().items()}
        else:
            wait += 1
        print(f'epoch {ep + 1:3d}  dogrulama RMSE {val:.4f} m/s' + ('  *' if wait == 0 else ''))
        if wait >= 12:
            print('Dogrulama 12 epoch iyilesmedi, durduruldu.')
            break
    net.load_state_dict(best_state)

    print('\nSonuc (her eksen ayri):')
    report('egitim', predict(xtr), ytr)
    report('dogrulama', predict(xva), yva)
    pte = predict(xte)
    report('test', pte, yte)

    torch.save(best_state, os.path.join(out, 'dvl_model.pt'))
    with open(os.path.join(out, 'dvl_model.json'), 'w') as f:
        json.dump({'inputs': INPUTS, 'targets': TARGETS, 'window': a.window,
                   'hidden': a.hidden, 'mean': mean.tolist(), 'std': std.tolist(),
                   'train': a.train, 'val': a.val, 'test': a.test}, f, indent=1)

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        n = min(len(yte), 8 * 120)                     # testin ilk 2 dakikasi
        tt = np.arange(n) / 8.0
        fig, ax = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
        for k, name in enumerate('uvw'):
            ax[k].plot(tt, yte[:n, k], label='DVL', lw=1.2)
            ax[k].plot(tt, pte[:n, k], label='model', lw=1.0)
            ax[k].set_ylabel(f'{name} [m/s]')
            ax[k].grid(alpha=0.3)
        ax[0].legend()
        ax[2].set_xlabel('zaman [s]')
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'test_plot.png'), dpi=110)
    except ImportError:
        pass
    print(f'\nKaydedildi: {out}/dvl_model.pt, dvl_model.json, test_plot.png')


if __name__ == '__main__':
    main()
