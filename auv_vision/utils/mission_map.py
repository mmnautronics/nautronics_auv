import math
from collections import deque

import cv2
import numpy as np


def part_position(gate_xyz, gate_yaw, offset_x, offset_y):
    x, y, z = gate_xyz
    return np.array([x + offset_x * math.sin(gate_yaw),
                     y - offset_x * math.cos(gate_yaw),
                     z - offset_y])


def rough_part_position(u, v, box_height_px, part_height, K, dist_coeffs, R_oc, t_oc):
    if box_height_px <= 0.0:
        return None
    dist = np.asarray(dist_coeffs, dtype=np.float64)
    point = np.array([[[u, v]]], dtype=np.float64)
    xn, yn = cv2.undistortPoints(point, K, dist if dist.size else None)[0, 0]
    depth = K[1, 1] * part_height / box_height_px
    return R_oc @ np.array([xn * depth, yn * depth, depth]) + t_oc


class PartSightings:
    def __init__(self, window=30):
        self.hits = 0
        self.last_seen = None
        self.positions = deque(maxlen=window)

    def seen(self, now):
        self.hits += 1
        self.last_seen = now

    def add_position(self, xyz):
        self.positions.append(np.asarray(xyz, dtype=np.float64))

    @property
    def position(self):
        return np.median(np.stack(self.positions), axis=0) if self.positions else None

    def visible(self, now, hold_s):
        return self.last_seen is not None and 0.0 <= now - self.last_seen < hold_s


class Trail:
    def __init__(self, min_step=0.05, max_points=5000):
        self.min_step = min_step
        self.points = deque(maxlen=max_points)

    def add(self, x, y, z):
        if self.points and math.dist(self.points[-1], (x, y, z)) < self.min_step:
            return
        self.points.append((x, y, z))
