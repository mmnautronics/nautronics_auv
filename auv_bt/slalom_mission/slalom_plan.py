import math
from dataclasses import dataclass
from typing import Optional, Tuple

SIDE_LEFT = {'survey': True, 'left': True, 'sar': False, 'right': False}


@dataclass
class LayerGeom:
    key: int
    red: Tuple[float, float]
    left: Optional[Tuple[float, float]]
    right: Optional[Tuple[float, float]]
    normal_yaw: float
    z: Optional[float] = None
    z_top: Optional[float] = None
    z_bottom: Optional[float] = None
    red_hits: int = 0


@dataclass
class PassPoint:
    layer: LayerGeom
    x: float
    y: float
    z: float
    yaw: float

    @property
    def d(self):
        return math.cos(self.yaw), math.sin(self.yaw)

    def progress(self, x, y):
        dx, dy = self.d
        return (x - self.x) * dx + (y - self.y) * dy

    def lateral(self, x, y):
        dx, dy = self.d
        return -(x - self.x) * dy + (y - self.y) * dx

    def offset(self, along):
        dx, dy = self.d
        return (self.x + along * dx, self.y + along * dy, self.z)


def side_is_left(side):
    if side not in SIDE_LEFT:
        raise ValueError(f'side {side!r} not in {sorted(SIDE_LEFT)}')
    return SIDE_LEFT[side]


def pass_depth(layer, p):
    z = p['pass_depth']
    if p['depth_mode'] == 'layer' and layer.z is not None:
        z = layer.z
        if layer.z_top is not None and layer.z_bottom is not None:
            lo = layer.z_bottom + p['depth_margin']
            hi = layer.z_top - p['depth_margin']
            if lo <= hi:
                z = min(max(z, lo), hi)
    return min(max(z, p['depth_min']), p['depth_max'])


def pass_point(layer, p):
    left = side_is_left(p['side'])
    nx, ny = -math.sin(layer.normal_yaw), math.cos(layer.normal_yaw)
    white = layer.left if left else layer.right
    sign = 1.0 if left else -1.0
    rx, ry = layer.red
    if white is not None:
        x, y = 0.5 * (rx + white[0]), 0.5 * (ry + white[1])
    else:
        x, y = rx + sign * p['nominal_half_gap'] * nx, ry + sign * p['nominal_half_gap'] * ny
    return PassPoint(layer, x, y, pass_depth(layer, p), layer.normal_yaw)


def gates_ahead(layers, pose, p):
    gates = [pass_point(layer, p) for layer in layers]
    return [g for g in gates if g.progress(pose.x, pose.y) < p['pass_margin']]


def build_route(gates, pose, p):
    points = []
    for i, g in enumerate(gates):
        gaps = []
        if i > 0:
            gaps.append(math.hypot(g.x - gates[i - 1].x, g.y - gates[i - 1].y))
        if i + 1 < len(gates):
            gaps.append(math.hypot(g.x - gates[i + 1].x, g.y - gates[i + 1].y))
        through = min([p['through_margin']] + [0.35 * d for d in gaps])
        if i > 0 or g.progress(pose.x, pose.y) < -through:
            points.append(g.offset(-through))
        points.append(g.offset(0.0))
        points.append(g.offset(through))
    if gates:
        points[-1] = gates[-1].offset(max(p['exit_dist'], p['through_margin']))
    return points


def approach_target(gate, pose, p):
    if gate.progress(pose.x, pose.y) > -p['approach_dist'] + p['approach_skip']:
        return (pose.x, pose.y, gate.z), gate.yaw
    return gate.offset(-p['approach_dist']), gate.yaw


def route_shift(a, b):
    if [g.layer.key for g in a] != [g.layer.key for g in b]:
        return float('inf')
    return max(math.hypot(ga.x - gb.x, ga.y - gb.y) for ga, gb in zip(a, b))
