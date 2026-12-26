"""Egitilen GRU modelini PyTorch olmadan, yalnizca numpy ile calistirir.

Agirliklar export_model.py ile .npz dosyasina aktarilir. Denklemler PyTorch'un
nn.GRU'su ile ayni (kapi sirasi r, z, n).
"""

import numpy as np


def _sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


class NumpyGRUModel:

    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.layers = []
        k = 0
        while f'gru.weight_ih_l{k}' in z:
            self.layers.append(tuple(z[f'gru.{n}_l{k}']
                                     for n in ('weight_ih', 'weight_hh', 'bias_ih', 'bias_hh')))
            k += 1
        self.w1, self.b1 = z['head.0.weight'], z['head.0.bias']
        self.w2, self.b2 = z['head.2.weight'], z['head.2.bias']
        self.mean, self.std = z['mean'], z['std']
        self.window = int(z['window'])
        self.inputs = [str(s) for s in z['inputs']]

    def predict(self, feats):
        """feats: (window, girdi sayisi), normalize edilmemis. Donus: [u, v, w]."""
        x = (np.asarray(feats, dtype=np.float64) - self.mean) / self.std
        for wih, whh, bih, bhh in self.layers:
            hn = whh.shape[1]
            h = np.zeros(hn)
            out = []
            for gi in x @ wih.T + bih:
                gh = whh @ h + bhh
                r = _sigmoid(gi[:hn] + gh[:hn])
                zt = _sigmoid(gi[hn:2 * hn] + gh[hn:2 * hn])
                n = np.tanh(gi[2 * hn:] + r * gh[2 * hn:])
                h = (1.0 - zt) * n + zt * h
                out.append(h)
            x = np.array(out)
        y = np.maximum(0.0, self.w1 @ x[-1] + self.b1)
        return self.w2 @ y + self.b2
