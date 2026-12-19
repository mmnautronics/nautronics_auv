import math

import py_trees
from mission_common.behaviours.search import SearchTurn
from mission_common.context import MotionGoal

from ..slalom_plan import approach_target, build_route, route_shift

Status = py_trees.common.Status


class SearchSlalom(SearchTurn):

    target = 'SLALOM'

    def target_seen(self):
        return self.ctx.slalom_seen()

    def target_locked(self):
        return self.ctx.slalom_locked()

    def summary(self):
        return self.ctx.summary()

    def turn_sign(self):
        ctx = self.ctx
        msg, o = ctx.slalom, ctx.odom
        if msg is None or o is None or not msg.pipes:
            return 1.0
        lat = sum(-math.sin(o.yaw) * (q.position.x - o.x) + math.cos(o.yaw) * (q.position.y - o.y)
                  for q in msg.pipes) / len(msg.pipes)
        ctx.log().info(f'{len(msg.pipes)} boru görülüyor, ortalama yanal {lat:+.2f} m')
        return 1.0 if lat >= 0.0 else -1.0


def look_goal(offset_deg):
    def goal(ctx):
        o = ctx.odom
        if o is None:
            return None
        msg = ctx.slalom
        center = msg.course_yaw if msg is not None and msg.course_known else o.yaw
        yaw = math.atan2(math.sin(center + math.radians(offset_deg)),
                         math.cos(center + math.radians(offset_deg)))
        return MotionGoal([(o.x, o.y, o.z)], final_yaw=yaw)
    return goal


def approach_goal(ctx):
    gates = ctx.gates()
    if not gates or ctx.odom is None:
        return None
    point, yaw = approach_target(gates[0], ctx.odom, ctx.p)
    ctx.log().info(f'Yaklaşma: ilk geçiş ({gates[0].x:.2f}, {gates[0].y:.2f}, '
                   f'{gates[0].z:.2f}), yön {math.degrees(yaw):.1f}°')
    return MotionGoal([point], final_yaw=yaw)


class TraverseSlalom(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, timeout_s=240.0):
        super().__init__(name)
        self.ctx = ctx
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        self.ctx.setup(kwargs['node'])

    def initialise(self):
        self.start = self.ctx.now()
        self.route = None
        self.goal = None
        self.sent_at = None
        self.failures = 0
        self.idle_since = None
        self.tracked = []

    def _send(self, gates):
        ctx, p = self.ctx, self.ctx.p
        points = build_route(gates, ctx.odom, p)
        self.goal = MotionGoal(points, final_yaw=gates[-1].yaw, fixed_heading=False,
                               timeout_s=p['traverse_goal_timeout_s'])
        ctx.send_goal(self.goal)
        self.route = gates
        self.sent_at = ctx.now()
        self.idle_since = None
        desc = ', '.join(f'({g.x:.2f}, {g.y:.2f}, {g.z:.2f})' for g in gates)
        ctx.log().info(f'Rota: {len(gates)} katman, {len(points)} nokta; geçişler {desc}')

    def _update_passed(self):
        ctx, p = self.ctx, self.ctx.p
        o = ctx.odom
        for g in self.tracked:
            if g.progress(o.x, o.y) >= p['pass_margin'] and ctx.mark_passed(g):
                lat = g.lateral(o.x, o.y)
                ctx.log().info(f'KATMAN GEÇİLDİ ({len(ctx.passed)}/{p["num_layers"]}): '
                               f'geçiş noktası ({g.x:.2f}, {g.y:.2f}), yanal sapma {lat:+.2f} m, '
                               f'derinlik {o.z:.2f} (hedef {g.z:.2f})')

    def _need_replan(self, gates):
        ctx, p = self.ctx, self.ctx.p
        if self.route is None:
            return True
        shift = route_shift(self.route, gates)
        if shift == float('inf'):
            return True
        if ctx.now() - self.sent_at < p['replan_period_s'] or shift < p['replan_shift_m']:
            return False
        g = gates[0]
        return math.hypot(g.x - ctx.odom.x, g.y - ctx.odom.y) > p['replan_freeze_m']

    def update(self):
        ctx, p = self.ctx, self.ctx.p
        now = ctx.now()
        if now - self.start > self.timeout_s:
            self.feedback_message = f'zaman aşımı, {len(ctx.passed)} katman geçildi'
            return Status.FAILURE
        if not ctx.odom_fresh():
            self.feedback_message = 'odometri yok'
            return Status.RUNNING

        self._update_passed()
        gates = ctx.gates() if len(ctx.passed) < p['num_layers'] else []
        self.tracked = gates or self.tracked
        status = ctx.goal_status if ctx.goal is self.goal else None

        if status in ('FAILED', 'REJECTED'):
            self.failures += 1
            ctx.log().warn(f'Rota takibi {status}: {ctx.goal_message} '
                           f'({self.failures}/{p["max_goal_failures"]})')
            if self.failures >= p['max_goal_failures']:
                self.feedback_message = f'rota takibi başarısız: {ctx.goal_message}'
                return Status.FAILURE
            self.route = None
            self.goal = None
            status = None

        if gates:
            if self._need_replan(gates) or status == 'SUCCEEDED':
                if not ctx.path_server_ready():
                    self.feedback_message = 'path_follower yok'
                    return Status.RUNNING
                self._send(gates)
            g = gates[0]
            self.feedback_message = (f'{len(ctx.passed)}/{p["num_layers"]} geçildi, sıradaki '
                                     f'geçişe {-g.progress(ctx.odom.x, ctx.odom.y):.2f} m, '
                                     f'{len(gates)} katman önde')
            return Status.RUNNING

        if status in ('PENDING', 'ACTIVE'):
            self.feedback_message = f'{len(ctx.passed)} geçildi, çıkış noktasına gidiliyor'
            return Status.RUNNING

        if len(ctx.passed) >= p['num_layers']:
            self.feedback_message = f'tüm katmanlar geçildi ({len(ctx.passed)})'
            return Status.SUCCESS
        if self.idle_since is None:
            self.idle_since = now
            ctx.log().info(f'{len(ctx.passed)} katman geçildi, önde katman yok; '
                           f'{p["layer_wait_s"]:.0f} s yenisi bekleniyor')
        if now - self.idle_since < p['layer_wait_s']:
            self.feedback_message = f'yeni katman bekleniyor ({ctx.summary()})'
            return Status.RUNNING
        if len(ctx.passed) >= p['min_layers']:
            ctx.log().warn(f'Yalnızca {len(ctx.passed)}/{p["num_layers"]} katman bulundu, '
                           'görev bitiriliyor')
            self.feedback_message = f'{len(ctx.passed)} katman geçildi'
            return Status.SUCCESS
        self.feedback_message = 'geçilecek katman bulunamadı'
        return Status.FAILURE

    def terminate(self, new_status):
        if new_status in (Status.INVALID, Status.FAILURE) and self.goal is not None \
                and self.ctx.goal is self.goal:
            self.ctx.cancel_goal()
