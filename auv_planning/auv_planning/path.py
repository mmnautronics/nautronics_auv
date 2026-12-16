"""Duz cizgi parcalarindan olusan yol ve lookahead (havuc) takibi.

ROS'a bagimli degil; birim testleri ROS olmadan calisir.
"""

import math


class Path:
    """Noktalar listesi: [(x, y, z), ...], odom cercevesinde.

    Her adimda aracin konumuna gore bir "havuc" noktasi uretir: aracin yol
    uzerindeki izdusumunden `lookahead` metre ileride. PID bu havuca gider.
    Havuc hep yol uzerinde oldugu icin arac yoldan saparsa yola geri cekilir;
    hep ayni mesafede ileride oldugu icin arac sabit hizla ilerler.
    """

    def __init__(self, points, start_yaw=0.0):
        if len(points) < 2:
            raise ValueError('Yol en az iki nokta ister')
        self.points = [tuple(float(v) for v in p) for p in points]
        self.seg = 0                 # su anki parca: points[seg] -> points[seg+1]
        self.done = False
        self.heading = start_yaw     # dikey parcada ve sonda korunan yaw

    @property
    def n_segments(self):
        return len(self.points) - 1

    def segment(self):
        return self.points[self.seg], self.points[self.seg + 1]

    def update(self, x, y, z, yaw, lookahead, switch_radius, tol_z,
               align_tol=None):
        """Parca gecislerini yapar ve havucu dondurur.

        Donus: (cx, cy, cz, cyaw, event). event None ya da
        ('waypoint', i) / ('done', i) olur.
        align_tol (rad) verilirse, arac parca yonune bu kadar donmeden
        ilerlemez: havuc izdusum noktasinda tutulur.
        """
        event = None
        if not self.done:
            a, b = self.segment()
            last = self.seg == self.n_segments - 1
            dist_b = math.hypot(b[0] - x, b[1] - y)
            # Noktaya switch_radius kadar yaklasinca siradaki parcaya gec.
            # Son noktada gorev biter ama arac o noktada tutulmaya devam eder.
            z_ok = z is None or abs(b[2] - z) < tol_z      # z None: dikey kontrol yok
            if dist_b < switch_radius and z_ok:
                if last:
                    self.done = True
                    event = ('done', self.seg + 1)
                else:
                    self.seg += 1
                    event = ('waypoint', self.seg)

        a, b = self.segment()
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg_len = math.hypot(dx, dy)

        if self.done or seg_len < 1e-3:
            # Dikey parca (yerinde dalis/cikis) ya da gorev bitti: noktada dur.
            if seg_len >= 1e-3:
                self.heading = math.atan2(dy, dx)
            return b[0], b[1], b[2], self.heading, event

        self.heading = math.atan2(dy, dx)

        # Aracin parca uzerindeki izdusumu (0..seg_len)
        s = ((x - a[0]) * dx + (y - a[1]) * dy) / seg_len
        s = max(0.0, min(seg_len, s))

        if align_tol is not None:
            yaw_err = math.atan2(math.sin(self.heading - yaw), math.cos(self.heading - yaw))
            if abs(yaw_err) > align_tol:
                lookahead = 0.0      # once don, sonra ilerle

        s_c = min(seg_len, s + lookahead)
        f = s_c / seg_len
        cx = a[0] + f * dx
        cy = a[1] + f * dy
        cz = a[2] + f * (b[2] - a[2])
        return cx, cy, cz, self.heading, event
