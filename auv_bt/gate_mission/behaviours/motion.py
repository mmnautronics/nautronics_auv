import math

import py_trees

from ..context import MotionGoal

Status = py_trees.common.Status


class WaitForOdom(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, timeout_s=30.0):
        super().__init__(name)
        self.ctx = ctx
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def initialise(self):
        self.start = None

    def update(self):
        now = self.ctx.now()
        if self.start is None or now < self.start:
            self.start = now
        if self.ctx.odom_fresh():
            o = self.ctx.odom
            self.feedback_message = f'({o.x:.2f}, {o.y:.2f}, {o.z:.2f})'
            return Status.SUCCESS
        if now - self.start > self.timeout_s:
            self.feedback_message = 'odometri gelmedi'
            return Status.FAILURE
        return Status.RUNNING


class FollowPathTo(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, goal_fn, timeout_s=120.0, server_timeout_s=10.0):
        super().__init__(name)
        self.ctx = ctx
        self.goal_fn = goal_fn
        self.timeout_s = timeout_s
        self.server_timeout_s = server_timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def initialise(self):
        self.goal = self.goal_fn(self.ctx)
        self.start = self.ctx.now()
        self.sent = False

    def _send(self):
        self.goal.timeout_s = self.timeout_s
        self.ctx.send_goal(self.goal)
        self.sent = True
        e = self.goal.end
        yaw = '' if self.goal.final_yaw is None else f' yaw {math.degrees(e.yaw):.1f}°'
        self.ctx.log().info(f'{self.name}: hedef ({e.x:.2f}, {e.y:.2f}, {e.z:.2f}){yaw}, '
                            f'{len(self.goal.points)} nokta')

    def update(self):
        ctx = self.ctx
        if self.goal is None:
            self.feedback_message = 'hedef yok'
            return Status.FAILURE
        if not self.sent:
            if ctx.path_server_ready():
                self._send()
            elif ctx.now() - self.start > self.server_timeout_s:
                self.feedback_message = 'path_follower action sunucusu yok'
                return Status.FAILURE
            return Status.RUNNING
        status = ctx.goal_status
        fb = ctx.feedback
        if fb is not None:
            self.feedback_message = (f'parça {fb.segment}/{fb.segments}, kalan '
                                     f'{fb.distance_to_end:.2f} m, dyaw {fb.yaw_error_deg:.1f}°')
        if status == 'SUCCEEDED':
            ctx.log().info(f'{self.name}: varıldı ({self.feedback_message})')
            return Status.SUCCESS
        if status in ('FAILED', 'REJECTED'):
            self.feedback_message = f'{status}: {ctx.goal_message}'
            return Status.FAILURE
        if ctx.now() - self.start > self.timeout_s + 5.0:
            self.feedback_message = f'zaman aşımı ({self.feedback_message})'
            return Status.FAILURE
        return Status.RUNNING

    def terminate(self, new_status):
        if new_status in (Status.INVALID, Status.FAILURE) and self.ctx.goal is self.goal:
            self.ctx.cancel_goal()


class Dwell(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, duration_s):
        super().__init__(name)
        self.ctx = ctx
        self.duration_s = duration_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def initialise(self):
        self.start = self.ctx.now()

    def update(self):
        left = self.duration_s - (self.ctx.now() - self.start)
        self.feedback_message = f'{max(left, 0.0):.1f} s'
        return Status.SUCCESS if left <= 0.0 else Status.RUNNING


class CancelMotion(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def update(self):
        self.ctx.cancel_goal()
        return Status.SUCCESS


def dive_goal(depth_key):
    def goal(ctx):
        o = ctx.odom
        if o is None:
            return None
        ctx.search_heading = o.yaw
        return MotionGoal([(o.x, o.y, ctx.p[depth_key])], final_yaw=o.yaw)
    return goal


def plan_goal(*attrs):
    def goal(ctx):
        if ctx.plan is None:
            return None
        poses = [getattr(ctx.plan, a) for a in attrs]
        return MotionGoal([(q.x, q.y, q.z) for q in poses], final_yaw=ctx.plan.pass_yaw)
    return goal
