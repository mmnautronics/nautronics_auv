import math


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Maneuvers:
    """Rastgele manevra uretici. ROS'tan bagimsiz, tek basina test edilebilir.

    Her parca bir manevra turu secer ve suresi boyunca (surge, sway, yaw)
    komutunu zamana gore uretir. Parca basinda onceki komuttan yumusakca gecilir.
    Ayrica derinlik hedefini verir: sabit ya da dalgali.
    """

    KINDS = {           # tur: (agirlik, en kisa sure, en uzun sure) [s]
        'step':    (20, 3.0, 8.0),     # 1-3 eksende sabit komut
        'steady':  (8, 12.0, 20.0),    # uzun sabit hiz: kalici hiz bolgesi
        'sine':    (15, 8.0, 16.0),    # her eksende farkli frekansta sinus
        'chirp':   (8, 15.0, 25.0),    # tek eksen, frekansi yavasca artan sinus
        'circle':  (12, 8.0, 16.0),    # sabit ileri + sabit donus (yay/cember)
        'zigzag':  (10, 10.0, 20.0),   # sabit ileri, donus yonu periyodik degisir
        'reverse': (10, 4.0, 8.0),     # bir eksende tam hiz, yarida ters yon
        'heave':   (10, 8.0, 16.0),    # derinlik dalgali, yatayda hafif hareket
        'coast':   (7, 3.0, 6.0),      # motorlar kapali, arac suzulur
    }

    def __init__(self, rng, limits, z_range):
        self.r = rng
        self.lim = limits           # (surge, sway, yaw) en buyuk komut
        self.z_lo, self.z_hi = z_range
        self.kind = 'coast'
        self.t0 = self.end = 0.0
        self.ramp = 0.5
        self.start_cmd = (0.0, 0.0, 0.0)
        self.p = {}
        self.z_base = 0.5 * (self.z_lo + self.z_hi)
        self.z_wave = None          # (genlik, frekans, faz)

    def amp(self, axis, lo=0.4):
        return self.r.choice((-1, 1)) * self.r.uniform(lo, 1.0) * self.lim[axis]

    def new(self, t, current_cmd):
        r = self.r
        names = list(self.KINDS)
        self.kind = r.choices(names, weights=[self.KINDS[k][0] for k in names])[0]
        _, dmin, dmax = self.KINDS[self.kind]
        self.t0, self.end = t, t + r.uniform(dmin, dmax)
        self.start_cmd = current_cmd
        self.ramp = r.uniform(0.05, 1.5)    # bazen ani, bazen yumusak gecis
        self.z_wave = None
        k, p = self.kind, {}
        if k in ('step', 'steady'):
            n = r.choices([1, 2, 3], weights=[40, 35, 25])[0]
            axes = r.sample([0, 1, 2], n)
            p['goal'] = tuple(self.amp(i) if i in axes else 0.0 for i in range(3))
        elif k == 'sine':
            axes = r.sample([0, 1, 2], r.choice([1, 2, 3]))
            p['waves'] = [(i, self.amp(i, 0.4), r.uniform(0.05, 0.4), r.uniform(0, 6.283))
                          for i in axes]
        elif k == 'chirp':
            p['axis'] = r.randrange(3)
            p['a'] = self.amp(p['axis'], 0.5)
            p['f0'], p['f1'] = 0.03, r.uniform(0.3, 0.6)
        elif k == 'circle':
            p['goal'] = (abs(self.amp(0, 0.4)), self.amp(1, 0.0) * 0.3, self.amp(2, 0.4))
        elif k == 'zigzag':
            p['u'] = abs(self.amp(0, 0.4))
            p['y'] = abs(self.amp(2, 0.5))
            p['period'] = r.uniform(4.0, 10.0)
        elif k == 'reverse':
            p['axis'] = r.randrange(3)
            p['a'] = self.amp(p['axis'], 0.6)
        elif k == 'heave':
            p['goal'] = (self.amp(0, 0.0) * 0.5, self.amp(1, 0.0) * 0.5, 0.0)
            amp = r.uniform(0.15, 0.45)
            self.z_base = clamp(self.z_base, self.z_lo + amp, self.z_hi - amp)
            self.z_wave = (amp, r.uniform(0.05, 0.2), r.uniform(0, 6.283))
        self.p = p
        if k not in ('heave', 'coast') and r.random() < 0.4:
            self.z_base = r.uniform(self.z_lo, self.z_hi)

    def target(self, t):
        """Bu parcanin istedigi komut, gecis yumusatmasi olmadan."""
        k, p, tau = self.kind, self.p, t - self.t0
        cmd = [0.0, 0.0, 0.0]
        if k in ('step', 'steady', 'circle', 'heave'):
            cmd = list(p['goal'])
        elif k == 'sine':
            for i, a, f, ph in p['waves']:
                cmd[i] = a * math.sin(2 * math.pi * f * tau + ph)
        elif k == 'chirp':
            dur = self.end - self.t0
            ph = 2 * math.pi * (p['f0'] * tau + (p['f1'] - p['f0']) * tau * tau / (2 * dur))
            cmd[p['axis']] = p['a'] * math.sin(ph)
        elif k == 'zigzag':
            cmd[0] = p['u']
            cmd[2] = p['y'] if math.sin(2 * math.pi * tau / p['period']) >= 0 else -p['y']
        elif k == 'reverse':
            half = 0.5 * (self.end - self.t0)
            cmd[p['axis']] = p['a'] if tau < half else -p['a']
        return tuple(cmd)

    def command(self, t):
        f = clamp((t - self.t0) / self.ramp, 0.0, 1.0)
        return tuple(a + f * (b - a) for a, b in zip(self.start_cmd, self.target(t)))

    def depth(self, t):
        if self.z_wave is None:
            return self.z_base
        a, f, ph = self.z_wave
        return self.z_base + a * math.sin(2 * math.pi * f * (t - self.t0) + ph)
