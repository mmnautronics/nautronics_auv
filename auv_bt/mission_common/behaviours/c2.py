"""Hooks between a mission tree and the C2 (auv_c2 c2_bridge).

The referee starts the mission from the C2 screen; the c2_bridge then
publishes MissionStatus.state == RUNNING on /c2/status (latched). These
behaviours are not used by the existing trees yet; a competition tree
would put WaitForC2Start first and run the rest under C2NotAborted, e.g.

    root = Sequence('İleri görev', memory=True, children=[
        WaitForC2Start('K-K başlat bekle', ctx),
        Parallel('görev', policy=SuccessOnSelected([mission]), children=[
            C2NotAborted('K-K iptal yok', ctx), mission]),
    ])
"""

import py_trees
from auv_interfaces.msg import MissionStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

Status = py_trees.common.Status

STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)


class _C2Status:
    """One /c2/status subscription per node, shared by all C2 behaviours."""

    def __init__(self, node, topic):
        self.msg = None
        node.create_subscription(MissionStatus, topic, self._on_status, STATUS_QOS)

    def _on_status(self, msg):
        self.msg = msg

    @classmethod
    def get(cls, node, topic):
        subs = node.__dict__.setdefault('_c2_status', {})
        if topic not in subs:
            subs[topic] = cls(node, topic)
        return subs[topic]


class _C2Behaviour(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, topic='/c2/status'):
        super().__init__(name)
        self.ctx = ctx
        self.topic = topic
        self.c2 = None

    def setup(self, **kwargs):
        self.c2 = _C2Status.get(kwargs['node'], self.topic)

    @property
    def state(self):
        return None if self.c2 is None or self.c2.msg is None else self.c2.msg.state


class WaitForC2Start(_C2Behaviour):
    """RUNNING until the referee pressed Start; FAILURE if the run was aborted."""

    def update(self):
        state = self.state
        if state == MissionStatus.RUNNING:
            self.feedback_message = 'K-K: görev başladı'
            return Status.SUCCESS
        if state == MissionStatus.ABORTED:
            self.feedback_message = 'K-K: görev iptal edildi'
            return Status.FAILURE
        self.feedback_message = ('K-K durumu yok' if state is None
                                 else f'K-K: {self.c2.msg.state_text}, başlat bekleniyor')
        return Status.RUNNING


class C2NotAborted(_C2Behaviour):
    """RUNNING while the mission is not aborted, FAILURE as soon as it is."""

    def update(self):
        if self.state == MissionStatus.ABORTED:
            self.feedback_message = 'K-K: görev iptal edildi'
            return Status.FAILURE
        return Status.RUNNING
