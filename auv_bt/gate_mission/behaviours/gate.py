import math

import py_trees

from ..context import MotionGoal
from ..gate_plan import plan_gate_pass, plan_shift, wrap

Status = py_trees.common.Status


class SearchGate(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, timeout_s=180.0):
        super().__init__(name)
        self.ctx = ctx
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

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
        self.found = False
        self.turning = False
        self.dwell_until = self.start + p['search_dwell_s']
        ctx.log().info(f'Arama: {step:.0f}° adımlarla {self.n_steps} yön taranacak')

    def _angle_deg(self):
        return math.degrees(self.index * self.step)

    def _turn(self):
        ctx, p = self.ctx, self.ctx.p
        yaw = wrap(self.heading + self.index * self.step)
        ctx.send_goal(MotionGoal([(self.origin.x, self.origin.y, p['search_depth'])],
                                 final_yaw=yaw, timeout_s=p['search_goal_timeout_s']))
        self.turning = True

    def update(self):
        ctx, p = self.ctx, self.ctx.p
        now = ctx.now()
        if ctx.gate_locked():
            self.feedback_message = ctx.gate_summary()
            ctx.log().info(f'Kapı kilitlendi: {self.feedback_message}')
            return Status.SUCCESS
        if now - self.start > self.timeout_s:
            self.feedback_message = 'arama süresi doldu, kapı yok'
            return Status.FAILURE
        if ctx.odom is None:
            return Status.RUNNING

        seen = ctx.gate is not None and now - ctx.gate.received < p['track_lost_s']
        if seen:
            if not self.found:
                self.found = True
                self.turning = False
                ctx.cancel_goal()
                ctx.log().info(f'KAPI BULUNDU (+{self._angle_deg():.0f}°), duruldu: '
                               f'{ctx.gate_summary()}')
            self.feedback_message = f'kapı bulundu, kilit bekleniyor: {ctx.gate_summary()}'
            return Status.RUNNING
        if self.found:
            ctx.log().warn('Kapı kayboldu, aramaya devam')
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
            self.feedback_message = 'tam tur döndü, kapı yok'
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


class WaitForGateLock(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, timeout_s=20.0):
        super().__init__(name)
        self.ctx = ctx
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def initialise(self):
        self.start = self.ctx.now()

    def update(self):
        self.feedback_message = self.ctx.gate_summary()
        if self.ctx.gate_locked():
            return Status.SUCCESS
        if self.ctx.now() - self.start > self.timeout_s:
            return Status.FAILURE
        return Status.RUNNING


class PlanGatePass(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def update(self):
        ctx, p = self.ctx, self.ctx.p
        g, o = ctx.gate, ctx.odom
        if g is None or o is None:
            self.feedback_message = 'kapı ya da odometri yok'
            return Status.FAILURE
        plan = plan_gate_pass((g.x, g.y, g.z), g.yaw, (o.x, o.y), side=p['side'],
                              side_offset=p['side_offset'], approach_dist=p['approach_dist'],
                              exit_dist=p['exit_dist'], depth_offset=p['pass_depth_offset'])
        if plan.flipped:
            ctx.log().warn('Kapı yaw tahmini araca göre ters, 180° çevrildi (önden giriş)')
        if ctx.plan is not None:
            shift = plan_shift(ctx.plan, plan)
            ctx.log().info(f'Plan güncellendi, geçiş noktası {shift:.2f} m kaydı')
        ctx.plan = plan
        gp = plan.gate_point
        self.feedback_message = (f'{p["side"]}: geçiş ({gp.x:.2f}, {gp.y:.2f}, {gp.z:.2f}) '
                                 f'yön {math.degrees(plan.pass_yaw):.1f}°')
        ctx.log().info(f'Plan: {self.feedback_message} | {ctx.gate_summary()}')
        return Status.SUCCESS
