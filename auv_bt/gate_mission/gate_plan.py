import math
from dataclasses import dataclass

SIDE_SIGN = {'survey': -1.0, 'left': -1.0, 'center': 0.0, 'sar': 1.0, 'right': 1.0}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Pose:
    x: float
    y: float
    z: float
    yaw: float


@dataclass
class GatePlan:
    pre_gate: Pose
    gate_point: Pose
    exit: Pose
    pass_yaw: float
    flipped: bool


def plan_gate_pass(center, gate_yaw, vehicle_xy, side='survey', side_offset=0.762,
                   approach_dist=3.5, exit_dist=1.5, depth_offset=0.0):
    if side not in SIDE_SIGN:
        raise ValueError(f'side {side!r} not in {sorted(SIDE_SIGN)}')
    cx, cy, cz = center
    dx, dy = math.cos(gate_yaw), math.sin(gate_yaw)
    flipped = (vehicle_xy[0] - cx) * dx + (vehicle_xy[1] - cy) * dy > 0.0
    if flipped:
        dx, dy = -dx, -dy
    yaw = math.atan2(dy, dx)
    rx, ry = dy, -dx
    s = SIDE_SIGN[side] * side_offset
    px, py, pz = cx + s * rx, cy + s * ry, cz + depth_offset
    return GatePlan(
        pre_gate=Pose(px - approach_dist * dx, py - approach_dist * dy, pz, yaw),
        gate_point=Pose(px, py, pz, yaw),
        exit=Pose(px + exit_dist * dx, py + exit_dist * dy, pz, yaw),
        pass_yaw=yaw,
        flipped=flipped,
    )


def plan_shift(a, b):
    return math.hypot(a.gate_point.x - b.gate_point.x, a.gate_point.y - b.gate_point.y)
