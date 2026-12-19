import math

from auv_interfaces.msg import SlalomLayers
from mission_common.context import MissionContext

from .slalom_plan import gates_ahead, LayerGeom


def layer_geom(msg):
    red = msg.red
    left = (msg.white_left.position.x, msg.white_left.position.y) if msg.has_left else None
    right = (msg.white_right.position.x, msg.white_right.position.y) if msg.has_right else None
    tops = [q.z_top for q in pipes_of(msg) if q.height_known]
    bottoms = [q.z_bottom for q in pipes_of(msg) if q.height_known]
    return LayerGeom(
        key=red.id, red=(red.position.x, red.position.y), left=left, right=right,
        normal_yaw=msg.normal_yaw, z=msg.center_z if msg.depth_known else None,
        z_top=min(tops) if tops else None, z_bottom=max(bottoms) if bottoms else None,
        red_hits=red.hits)


def pipes_of(msg):
    out = [msg.red]
    if msg.has_left:
        out.append(msg.white_left)
    if msg.has_right:
        out.append(msg.white_right)
    return out


class SlalomContext(MissionContext):

    def __init__(self, params):
        super().__init__(params)
        self.slalom = None
        self.slalom_time = None
        self.passed = []

    def setup_task(self, node):
        node.create_subscription(SlalomLayers, self.p['layers_topic'], self._on_layers, 10)

    def _on_layers(self, msg):
        self.slalom = msg
        self.slalom_time = self.now()

    def slalom_fresh(self):
        return (self.slalom is not None
                and self.now() - self.slalom_time < self.p['layers_timeout_s'])

    def layers(self):
        if self.slalom is None:
            return []
        return [layer_geom(m) for m in self.slalom.layers]

    def gates(self):
        if self.odom is None:
            return []
        return gates_ahead(self.layers(), self.odom, self.p)

    def slalom_seen(self):
        return self.slalom_fresh() and len(self.slalom.layers) > 0

    def slalom_locked(self):
        if not self.slalom_seen():
            return False
        gates = self.gates()
        if not gates:
            return False
        first = gates[0].layer
        return (first.red_hits >= self.p['lock_min_hits']
                and (first.left is not None or first.right is not None))

    def mark_passed(self, gate):
        for x, y in self.passed:
            if math.hypot(gate.x - x, gate.y - y) < self.p['passed_merge_m']:
                return False
        self.passed.append((gate.x, gate.y))
        return True

    def summary(self):
        if self.slalom is None:
            return 'slalom yok'
        msg = self.slalom
        parts = []
        for m in msg.layers:
            sides = ('L' if m.has_left else '-') + ('R' if m.has_right else '-')
            parts.append(f'#{m.index} kırmızı ({m.red.position.x:.2f}, {m.red.position.y:.2f}) '
                         f'{sides} n={m.red.hits}')
        course = f'rota {math.degrees(msg.course_yaw):.0f}°' if msg.course_known else 'rota ?'
        return (f'{len(msg.pipes)} boru, {len(msg.layers)} katman, {course}; '
                + ' | '.join(parts))
