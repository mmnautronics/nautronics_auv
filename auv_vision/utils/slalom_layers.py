import math
from dataclasses import dataclass
from typing import List, Optional

import numpy as np

RED = 'red'
WHITE = 'white'


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Layer:
    red: object
    left: Optional[object]
    right: Optional[object]
    normal_yaw: float
    s: float

    @property
    def pipes(self):
        return [p for p in (self.red, self.left, self.right) if p is not None]

    @property
    def center_z(self):
        zs = [p.z_mid for p in self.pipes if p.z_mid is not None]
        return float(np.mean(zs)) if zs else None


def frame(yaw):
    d = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-d[1], d[0]])
    return d, n


def group_layers(pipes, course_yaw, along_tol=0.7, min_white_offset=0.4,
                 max_white_offset=2.5):
    d, n = frame(course_yaw)
    reds = sorted([p for p in pipes if p.color == RED], key=lambda p: float(p.x @ d))
    whites = [p for p in pipes if p.color == WHITE]

    anchors = []
    for r in reds:
        s = float(r.x @ d)
        if anchors and s - anchors[-1][1] < along_tol:
            if r.hits > anchors[-1][0].hits:
                anchors[-1] = (r, s)
            continue
        anchors.append((r, s))

    choices = [{'left': None, 'right': None} for _ in anchors]
    for w in whites:
        sw = float(w.x @ d)
        best = None
        for k, (r, sr) in enumerate(anchors):
            ds = abs(sw - sr)
            lat = float((w.x - r.x) @ n)
            if ds > along_tol or not (min_white_offset <= abs(lat) <= max_white_offset):
                continue
            if best is None or ds < best[0]:
                best = (ds, k, lat)
        if best is None:
            continue
        _, k, lat = best
        side = 'left' if lat > 0 else 'right'
        cur = choices[k][side]
        if cur is None or abs(lat) < cur[1]:
            choices[k][side] = (w, abs(lat))

    layers = []
    for (r, s), ch in zip(anchors, choices):
        left = ch['left'][0] if ch['left'] else None
        right = ch['right'][0] if ch['right'] else None
        layers.append(Layer(r, left, right, layer_normal(r, left, right, course_yaw), s))
    return layers


def select_chain(layers, max_gap):
    if not layers or max_gap is None or max_gap <= 0.0:
        return layers
    chains = [[layers[0]]]
    for layer in layers[1:]:
        if float(np.linalg.norm(layer.red.x - chains[-1][-1].red.x)) <= max_gap:
            chains[-1].append(layer)
        else:
            chains.append([layer])

    def score(chain):
        return sum(1 + (x.left is not None) + (x.right is not None) for x in chain)
    return max(chains, key=score)


def layer_normal(red, left, right, course_yaw):
    if left is not None and right is not None:
        v = left.x - right.x
    elif left is not None:
        v = left.x - red.x
    elif right is not None:
        v = red.x - right.x
    else:
        return course_yaw
    yaw = math.atan2(v[1], v[0]) - math.pi / 2.0
    if math.cos(wrap(yaw - course_yaw)) < 0.0:
        yaw += math.pi
    return wrap(yaw)


MAX_COURSE_CHANGE = math.radians(35.0)


def refine_course(layers, course_yaw, max_change=MAX_COURSE_CHANGE):
    sx = sy = 0.0
    for layer in layers:
        weight = (layer.left is not None) + (layer.right is not None)
        if weight == 0:
            continue
        if abs(wrap(layer.normal_yaw - course_yaw)) > max_change:
            continue
        sx += weight * math.cos(layer.normal_yaw)
        sy += weight * math.sin(layer.normal_yaw)
    if sx == 0.0 and sy == 0.0:
        return course_yaw, False
    return math.atan2(sy, sx), True


class SlalomLayerer:

    def __init__(self, along_tol=0.7, min_white_offset=0.4, max_white_offset=2.5,
                 course_alpha=0.2, fixed_course=None, max_gap=4.0):
        self.along_tol = along_tol
        self.max_gap = max_gap
        self.min_white_offset = min_white_offset
        self.max_white_offset = max_white_offset
        self.course_alpha = course_alpha
        self.fixed_course = fixed_course
        self.reset()

    def reset(self):
        self.course_yaw = self.fixed_course
        self.course_refined = self.fixed_course is not None

    def seed(self, yaw):
        if self.course_yaw is None:
            self.course_yaw = yaw

    def update(self, pipes) -> List[Layer]:
        if self.course_yaw is None:
            return []

        def group(yaw):
            return select_chain(group_layers(pipes, yaw, self.along_tol, self.min_white_offset,
                                             self.max_white_offset), self.max_gap)
        layers = group(self.course_yaw)
        if self.fixed_course is None:
            est, ok = refine_course(layers, self.course_yaw)
            if ok:
                self.course_yaw = wrap(self.course_yaw
                                       + self.course_alpha * wrap(est - self.course_yaw))
                self.course_refined = True
                layers = group(self.course_yaw)
        return layers
