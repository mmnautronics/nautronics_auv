#!/usr/bin/env python3
"""Egitilen modeli (dvl_model.pt) ROS dugumunun okuyacagi dvl_model.npz'ye aktarir
ve numpy surumunun PyTorch ile ayni sonucu verdigini kontrol eder.

  source ~/dvl_venv/bin/activate
  python3 export_model.py            # varsayilan: ~/dvl_data/model
"""

import json
import os
import sys

import numpy as np
import torch
import torch.nn as nn

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'auv_dvl_learning'))
from gru_numpy import NumpyGRUModel  # noqa: E402


def main():
    mdir = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/dvl_data/model')
    cfg = json.load(open(os.path.join(mdir, 'dvl_model.json')))
    state = torch.load(os.path.join(mdir, 'dvl_model.pt'), map_location='cpu')

    arrays = {k: v.numpy() for k, v in state.items()}
    arrays.update(mean=np.array(cfg['mean']), std=np.array(cfg['std']),
                  window=np.array(cfg['window']), inputs=np.array(cfg['inputs']))
    out = os.path.join(mdir, 'dvl_model.npz')
    np.savez(out, **arrays)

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
    net.load_state_dict(state)
    net.eval()
    npm = NumpyGRUModel(out)
    rng = np.random.default_rng(0)
    raw = (rng.standard_normal((20, cfg['window'], len(cfg['inputs'])))
           * np.array(cfg['std']) + np.array(cfg['mean']))
    with torch.no_grad():
        ref = net(torch.tensor((raw - npm.mean) / npm.std, dtype=torch.float32)).numpy()
    diff = max(np.abs(npm.predict(r) - ref[k]).max() for k, r in enumerate(raw))
    print(f'Kaydedildi: {out}')
    print(f'numpy ile PyTorch arasindaki en buyuk fark: {diff:.2e} m/s '
          + ('(tamam)' if diff < 1e-4 else '(HATA: beklenenden buyuk)'))


if __name__ == '__main__':
    main()
