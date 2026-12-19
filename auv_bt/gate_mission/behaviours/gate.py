import math

import py_trees

from mission_common.behaviours.search import SearchTurn

from ..gate_plan import plan_gate_pass, plan_shift

Status = py_trees.common.Status


class SearchGate(SearchTurn):

    target = 'KAPI'

    def target_seen(self):
        g = self.ctx.gate
        return g is not None and self.ctx.now() - g.received < self.ctx.p['track_lost_s']

    def target_locked(self):
        return self.ctx.gate_locked()

    def summary(self):
        return self.ctx.gate_summary()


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
