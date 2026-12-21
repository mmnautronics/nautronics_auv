import math
from collections import deque
from dataclasses import dataclass

from geometry_msgs.msg import PoseWithCovarianceStamped
from mission_common.context import MissionContext
from mission_common.geometry import yaw_of


@dataclass
class GateEstimate:
    x: float
    y: float
    z: float
    yaw: float
    sigma_xy: float
    sigma_yaw: float
    received: float


class GateContext(MissionContext):

    def __init__(self, params):
        super().__init__(params)
        self.gate = None
        self.gate_times = deque(maxlen=200)
        self.plan = None

    def setup_task(self, node):
        node.create_subscription(PoseWithCovarianceStamped, self.p['gate_pose_topic'],
                                 self._on_gate, 10)

    def _on_gate(self, msg):
        p = msg.pose.pose.position
        c = msg.pose.covariance
        now = self.now()
        self.gate = GateEstimate(p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation),
                                 math.sqrt(max(c[0] + c[7], 0.0)), math.sqrt(max(c[35], 0.0)),
                                 now)
        self.gate_times.append(now)

    def gate_rate(self):
        now = self.now()
        window = self.p['lock_window_s']
        return sum(1 for t in self.gate_times if now - t < window) / window

    def gate_locked(self):
        g = self.gate
        if g is None or self.now() - g.received > self.p['lock_max_age_s']:
            return False
        return (g.sigma_xy < self.p['lock_sigma_xy']
                and math.degrees(g.sigma_yaw) < self.p['lock_sigma_yaw_deg']
                and self.gate_rate() * self.p['lock_window_s'] >= self.p['lock_min_updates'])

    def gate_summary(self):
        g = self.gate
        if g is None:
            return 'kapı yok'
        return (f'kapı ({g.x:.2f}, {g.y:.2f}, {g.z:.2f}) yaw {math.degrees(g.yaw):.1f}° '
                f'σ {g.sigma_xy:.3f} m / {math.degrees(g.sigma_yaw):.1f}° '
                f'{self.gate_rate():.1f} Hz, {self.now() - g.received:.1f} s önce')
