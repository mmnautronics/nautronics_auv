import math
from dataclasses import dataclass

import numpy as np


@dataclass
class PipeMeasurement:
    color: str
    xy: np.ndarray
    cov: np.ndarray
    z_top: float
    z_bottom: float
    height_known: bool
    stamp: float


class PipeTrack:

    def __init__(self, track_id, m):
        self.id = track_id
        self.color = m.color
        self.x = np.array(m.xy, dtype=np.float64)
        self.P = np.array(m.cov, dtype=np.float64)
        self.hits = 1
        self.color_votes = {m.color: 1}
        self.first_seen = m.stamp
        self.last_seen = m.stamp
        self.stamp = m.stamp
        self.z_top = None
        self.z_bottom = None
        self.height_hits = 0
        self._update_height(m)

    def _update_height(self, m):
        if not m.height_known:
            return
        self.height_hits += 1
        a = 1.0 / min(self.height_hits, 20)
        if self.z_top is None:
            self.z_top, self.z_bottom = m.z_top, m.z_bottom
        else:
            self.z_top += a * (m.z_top - self.z_top)
            self.z_bottom += a * (m.z_bottom - self.z_bottom)

    def predict(self, stamp, q):
        if stamp > self.stamp:
            self.P = self.P + np.eye(2) * q * (stamp - self.stamp)
            self.stamp = stamp

    def mahalanobis(self, m):
        y = m.xy - self.x
        S = self.P + m.cov
        return float(y @ np.linalg.solve(S, y))

    def update(self, m):
        y = m.xy - self.x
        S = self.P + m.cov
        K = self.P @ np.linalg.inv(S)
        self.x = self.x + K @ y
        IK = np.eye(2) - K
        self.P = IK @ self.P @ IK.T + K @ m.cov @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.hits += 1
        self.last_seen = m.stamp
        self.color_votes[m.color] = self.color_votes.get(m.color, 0) + 1
        self.color = max(self.color_votes, key=self.color_votes.get)
        self._update_height(m)

    @property
    def sigma_xy(self):
        return math.sqrt(max(np.trace(self.P), 0.0))

    @property
    def z_mid(self):
        if self.z_top is None:
            return None
        return 0.5 * (self.z_top + self.z_bottom)


class PipeTracker:

    def __init__(self, q=1e-4, gate_chi2=9.21, assoc_radius=0.6, min_hits=5,
                 tentative_timeout=3.0, merge_radius=0.25, max_sigma=0.6):
        self.q = q
        self.gate_chi2 = gate_chi2
        self.assoc_radius = assoc_radius
        self.min_hits = min_hits
        self.tentative_timeout = tentative_timeout
        self.merge_radius = merge_radius
        self.max_sigma = max_sigma
        self.reset()

    def reset(self):
        self.tracks = []
        self.next_id = 0

    def confirmed(self):
        return [t for t in self.tracks if t.hits >= self.min_hits and t.sigma_xy < self.max_sigma]

    def update(self, measurements, stamp):
        for t in self.tracks:
            t.predict(stamp, self.q)
        pairs = []
        for i, m in enumerate(measurements):
            for j, t in enumerate(self.tracks):
                dist = float(np.linalg.norm(m.xy - t.x))
                if dist > self.assoc_radius:
                    continue
                d2 = t.mahalanobis(m)
                if d2 > self.gate_chi2 and dist > 0.5 * self.assoc_radius:
                    continue
                penalty = 0.0 if t.color == m.color else 0.5
                pairs.append((d2 + penalty * self.gate_chi2, i, j))
        pairs.sort()
        used_m, used_t = set(), set()
        for _, i, j in pairs:
            if i in used_m or j in used_t:
                continue
            used_m.add(i)
            used_t.add(j)
            self.tracks[j].update(measurements[i])
        for i, m in enumerate(measurements):
            if i not in used_m:
                self.tracks.append(PipeTrack(self.next_id, m))
                self.next_id += 1
        self._prune(stamp)
        self._merge()

    def _prune(self, stamp):
        self.tracks = [t for t in self.tracks
                       if t.hits >= self.min_hits
                       or stamp - t.last_seen < self.tentative_timeout]

    def _merge(self):
        tracks = sorted(self.tracks, key=lambda t: -t.hits)
        kept = []
        for t in tracks:
            twin = next((k for k in kept
                         if np.linalg.norm(k.x - t.x) < self.merge_radius), None)
            if twin is None:
                kept.append(t)
                continue
            for color, n in t.color_votes.items():
                twin.color_votes[color] = twin.color_votes.get(color, 0) + n
            twin.color = max(twin.color_votes, key=twin.color_votes.get)
            twin.hits += t.hits
            twin.last_seen = max(twin.last_seen, t.last_seen)
        self.tracks = kept
