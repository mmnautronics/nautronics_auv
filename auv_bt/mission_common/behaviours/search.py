import math

import py_trees

from ..context import MotionGoal
from ..geometry import wrap

Status = py_trees.common.Status


class SearchTurn(py_trees.behaviour.Behaviour):

    target = 'hedef'
    depth_key = 'search_depth'

    def __init__(self, name, ctx, timeout_s=180.0):
        super().__init__(name)
        self.ctx = ctx
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def target_seen(self):
        raise NotImplementedError

    def target_locked(self):
        raise NotImplementedError

    def summary(self):
        return ''

    def turn_sign(self):
        return 1.0

    def initialise(self):
        ctx, p = self.ctx, self.ctx.p
        self.start = ctx.now()
        self.origin = ctx.odom
        self.heading = ctx.search_heading
        if self.heading is None:
            self.heading = self.origin.yaw
        step = abs(float(p['search_turn_step_deg']))
        self.step = math.radians(step)
        self.n_steps = max(1, int(round(360.0 / step)))
        self.index = 0
        self.sign = None
        self.found = False
        self.turning = False
        self.dwell_until = self.start + p['search_dwell_s']
        ctx.log().info(f'Arama: {step:.0f}° adımlarla {self.n_steps} yön taranacak')

    def _angle_deg(self):
        return math.degrees(self.index * self.step)

    def _turn(self):
        ctx, p = self.ctx, self.ctx.p
        if self.sign is None:
            self.sign = self.turn_sign()
            ctx.log().info(f'Arama yönü: {"sola" if self.sign > 0 else "sağa"}')
        yaw = wrap(self.heading + self.sign * self.index * self.step)
        ctx.send_goal(MotionGoal([(self.origin.x, self.origin.y, p[self.depth_key])],
                                 final_yaw=yaw, timeout_s=p['search_goal_timeout_s']))
        self.turning = True

    def update(self):
        ctx, p = self.ctx, self.ctx.p
        now = ctx.now()
        if self.target_locked():
            self.feedback_message = self.summary()
            ctx.log().info(f'{self.target} kilitlendi: {self.feedback_message}')
            return Status.SUCCESS
        if now - self.start > self.timeout_s:
            self.feedback_message = f'arama süresi doldu, {self.target} yok'
            return Status.FAILURE
        if ctx.odom is None:
            return Status.RUNNING

        if self.target_seen():
            if not self.found:
                self.found = True
                self.turning = False
                ctx.cancel_goal()
                ctx.log().info(f'{self.target} bulundu (+{self._angle_deg():.0f}°), duruldu: '
                               f'{self.summary()}')
            self.feedback_message = f'{self.target} bulundu, kilit bekleniyor: {self.summary()}'
            return Status.RUNNING
        if self.found:
            ctx.log().warn(f'{self.target} kayboldu, aramaya devam')
            self.found = False
            self.dwell_until = now + p['search_dwell_s']

        if self.turning:
            if ctx.goal_status in ('SUCCEEDED', 'FAILED', 'REJECTED'):
                if ctx.goal_status != 'SUCCEEDED':
                    ctx.log().warn(f'Dönüş: {ctx.goal_status} {ctx.goal_message}')
                self.turning = False
                self.dwell_until = now + p['search_dwell_s']
            self.feedback_message = f'dönüyor +{self._angle_deg():.0f}°'
            return Status.RUNNING
        if now < self.dwell_until:
            self.feedback_message = f'bakıyor +{self._angle_deg():.0f}°'
            return Status.RUNNING

        self.index += 1
        if self.index >= self.n_steps:
            self.feedback_message = f'tam tur döndü, {self.target} yok'
            return Status.FAILURE
        if not ctx.path_server_ready():
            self.feedback_message = 'path_follower yok'
            return Status.FAILURE
        ctx.log().info(f'Arama: +{self._angle_deg():.0f}°')
        self._turn()
        return Status.RUNNING

    def terminate(self, new_status):
        if new_status in (Status.INVALID, Status.FAILURE):
            self.ctx.cancel_goal()
