#!/usr/bin/env python3
import sys

import py_trees
import py_trees_ros
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future

from .behaviours.gate import PlanGatePass, SearchGate, WaitForGateLock
from .behaviours.lifecycle import EnsureLifecycleState
from .behaviours.motion import (
    CancelMotion, dive_goal, Dwell, FollowPathTo, plan_goal, WaitForOdom,
)
from .behaviours.vehicle import CallSetBool, EnsureVehicleMode
from .context import MissionContext

DEFAULTS = {
    'odom_topic': '/odometry/filtered',
    'vehicle_state_topic': '/vehicle/state',
    'gate_pose_topic': '/gate/pose',
    'follow_path_action': '/follow_path',
    'mode_service': '/change_mode',
    'arm_service': '/arm',
    'rc_output_enable_service': '/rc_output/enable',
    'yolo_node': '/universal_yolo_node',
    'gate_node': '/gate_estimation_node',
    'world_frame': 'odom',
    'vehicle_mode': 'ALT_HOLD',
    'tick_hz': 10.0,
    'odom_timeout': 0.5,
    'search_depth': -1.0,
    'search_turn_step_deg': 20.0,
    'search_dwell_s': 2.0,
    'search_goal_timeout_s': 30.0,
    'track_lost_s': 2.0,
    'lock_window_s': 2.0,
    'lock_min_updates': 10,
    'lock_sigma_xy': 0.15,
    'lock_sigma_yaw_deg': 5.0,
    'lock_max_age_s': 1.0,
    'side': 'survey',
    'side_offset': 0.762,
    'approach_dist': 3.5,
    'exit_dist': 1.5,
    'pass_depth_offset': 0.0,
    'refine_s': 3.0,
    'refine_lock_timeout_s': 10.0,
    'perception_timeout_s': 60.0,
    'dive_timeout_s': 60.0,
    'search_timeout_s': 180.0,
    'approach_timeout_s': 150.0,
    'pass_timeout_s': 90.0,
    'mission_timeout_s': 600.0,
    'deactivate_perception_on_finish': True,
}


def create_tree(ctx):
    p = ctx.p
    seq = py_trees.composites.Sequence

    prepare = seq('Hazırlık', memory=True, children=[
        WaitForOdom('EKF bekle', ctx),
        EnsureLifecycleState('YOLO aktif', ctx, p['yolo_node'], 'active',
                             p['perception_timeout_s']),
        EnsureLifecycleState('Kapı tahmini aktif', ctx, p['gate_node'], 'active',
                             p['perception_timeout_s']),
        EnsureVehicleMode('Mod + arm', ctx, p['vehicle_mode'], armed=True),
        CallSetBool('RC çıkışı aç', ctx, p['rc_output_enable_service']),
        FollowPathTo('Dalış', ctx, dive_goal('search_depth'), p['dive_timeout_s']),
    ])

    find = SearchGate('Kapıyı ara', ctx, p['search_timeout_s'])

    approach = seq('Yaklaş', memory=True, children=[
        PlanGatePass('Geçişi planla', ctx),
        FollowPathTo('Ön noktaya git', ctx, plan_goal('pre_gate'), p['approach_timeout_s']),
    ])

    refine = py_trees.composites.Selector('Hassaslaştır', memory=True, children=[
        seq('Ön noktada yeniden planla', memory=True, children=[
            Dwell('Ölçüm topla', ctx, p['refine_s']),
            WaitForGateLock('Kilit', ctx, p['refine_lock_timeout_s']),
            PlanGatePass('Planı güncelle', ctx),
            FollowPathTo('Ön noktaya hizalan', ctx, plan_goal('pre_gate'),
                         p['approach_timeout_s']),
        ]),
        py_trees.behaviours.Success('Eski planla devam'),
    ])

    passage = FollowPathTo('Kapıdan geç', ctx, plan_goal('gate_point', 'exit'),
                           p['pass_timeout_s'])

    finish = [CancelMotion('Hareketi durdur', ctx)]
    if p['deactivate_perception_on_finish']:
        finish += [
            EnsureLifecycleState('Kapı tahmini kapat', ctx, p['gate_node'], 'inactive'),
            EnsureLifecycleState('YOLO kapat', ctx, p['yolo_node'], 'inactive'),
        ]

    mission = seq('Kapı görevi', memory=True, children=[
        prepare, find, approach, refine, passage, seq('Bitir', memory=True, children=finish),
    ])
    return py_trees.decorators.Timeout('Görev süresi', mission, p['mission_timeout_s'])


class MissionRunner:

    def __init__(self, node, ctx, root):
        self.node = node
        self.ctx = ctx
        self.root = root
        self.tree = py_trees_ros.trees.BehaviourTree(root=root, unicode_tree_debug=False)
        self.last_tip = None
        self.last_report = 0.0
        self.done = Future()

    def setup(self):
        self.tree.setup(node=self.node, timeout=15.0)
        self.node.get_logger().info('\n' + py_trees.display.unicode_tree(self.root))
        self.tree.tick_tock(period_ms=1000.0 / self.ctx.p['tick_hz'],
                            post_tick_handler=self.after_tick)

    def after_tick(self, tree):
        log = self.node.get_logger()
        tip = self.root.tip()
        now = self.ctx.now()
        if tip is not None and (tip is not self.last_tip or now - self.last_report > 3.0):
            if tip is not self.last_tip:
                log.info(f'▶ {tip.name}')
            elif tip.feedback_message:
                log.info(f'  {tip.name}: {tip.feedback_message}')
            self.last_tip = tip
            self.last_report = now
        status = self.root.status
        if status in (py_trees.common.Status.SUCCESS, py_trees.common.Status.FAILURE):
            self.tree.timer.cancel()
            if status == py_trees.common.Status.SUCCESS:
                log.info('KAPI GÖREVİ TAMAMLANDI')
            else:
                self.ctx.cancel_goal()
                failed = self._failed_leaf(self.root)
                reason = f'{failed.name}: {failed.feedback_message}' if failed else '?'
                log.error(f'KAPI GÖREVİ BAŞARISIZ ({reason}); hareket durduruldu')
            log.info('\n' + py_trees.display.unicode_tree(self.root, show_status=True))
            self.done.set_result(status == py_trees.common.Status.SUCCESS)

    def _failed_leaf(self, behaviour):
        for child in behaviour.iterate():
            if child.status == py_trees.common.Status.FAILURE and not child.children:
                return child
        return None


def load_params(node):
    params = {}
    for name, default in DEFAULTS.items():
        node.declare_parameter(name, default)
        params[name] = node.get_parameter(name).value
    return params


def main(args=None):
    rclpy.init(args=args)
    node = Node('gate_mission')
    ctx = MissionContext(load_params(node))
    runner = MissionRunner(node, ctx, create_tree(ctx))
    ok = False
    try:
        runner.setup()
        rclpy.spin_until_future_complete(node, runner.done)
        ok = bool(runner.done.done() and runner.done.result())
    except (KeyboardInterrupt, ExternalShutdownException):
        if ctx.node is not None:
            ctx.cancel_goal()
    finally:
        runner.tree.shutdown()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
