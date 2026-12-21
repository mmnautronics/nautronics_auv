#!/usr/bin/env python3
import py_trees
from mission_common.behaviours.lifecycle import EnsureLifecycleState
from mission_common.behaviours.motion import (
    CancelMotion, dive_goal, Dwell, FollowPathTo, WaitForOdom,
)
from mission_common.behaviours.parameters import heading_deg, SetRemoteDouble
from mission_common.behaviours.vehicle import CallSetBool, EnsureVehicleMode
from mission_common.runner import run_mission

from .behaviours.slalom import approach_goal, look_goal, SearchSlalom, TraverseSlalom
from .context import SlalomContext

DEFAULTS = {
    'odom_topic': '/odometry/filtered',
    'vehicle_state_topic': '/vehicle/state',
    'layers_topic': '/slalom/layers',
    'follow_path_action': '/follow_path',
    'mode_service': '/change_mode',
    'arm_service': '/arm',
    'rc_output_enable_service': '/rc_output/enable',
    'detector_node': '/slalom_layer_detector',
    'yolo_node': '/slalom_yolo_node',
    'world_frame': 'odom',
    'vehicle_mode': 'ALT_HOLD',
    'tick_hz': 10.0,
    'odom_timeout': 0.5,
    'layers_timeout_s': 1.0,
    'side': 'survey',
    'nominal_half_gap': 0.75,
    'search_depth': -1.0,
    'pass_depth': -1.0,
    'depth_mode': 'layer',
    'depth_margin': 0.15,
    'depth_min': -2.0,
    'depth_max': -0.4,
    'search_turn_step_deg': 20.0,
    'search_dwell_s': 2.0,
    'search_goal_timeout_s': 30.0,
    'lock_min_hits': 10,
    'scan_deg': 40.0,
    'scan_dwell_s': 1.5,
    'scan_goal_timeout_s': 30.0,
    'approach_dist': 2.0,
    'approach_skip': 0.3,
    'refine_s': 3.0,
    'through_margin': 0.5,
    'exit_dist': 1.0,
    'pass_margin': 0.05,
    'passed_merge_m': 0.6,
    'num_layers': 3,
    'min_layers': 1,
    'replan_period_s': 1.0,
    'replan_shift_m': 0.15,
    'replan_freeze_m': 0.8,
    'layer_wait_s': 6.0,
    'max_goal_failures': 3,
    'traverse_goal_timeout_s': 120.0,
    'perception_timeout_s': 60.0,
    'dive_timeout_s': 60.0,
    'search_timeout_s': 180.0,
    'approach_timeout_s': 120.0,
    'traverse_timeout_s': 300.0,
    'mission_timeout_s': 600.0,
    'deactivate_perception_on_finish': True,
}


def perception_on(ctx, hint_ctx=None, hint_fn=heading_deg):
    p = ctx.p
    return [
        EnsureLifecycleState('Slalom YOLO aktif', ctx, p['yolo_node'], 'active',
                             p['perception_timeout_s']),
        SetRemoteDouble('Rota ipucu', hint_ctx or ctx, p['detector_node'], 'course_hint_deg',
                        hint_fn, p['perception_timeout_s']),
        EnsureLifecycleState('Slalom algılama aktif', ctx, p['detector_node'], 'active',
                             p['perception_timeout_s']),
    ]


def perception_off(ctx):
    p = ctx.p
    return [
        EnsureLifecycleState('Slalom algılama kapat', ctx, p['detector_node'], 'inactive'),
        EnsureLifecycleState('Slalom YOLO kapat', ctx, p['yolo_node'], 'inactive'),
    ]


def slalom_steps(ctx):
    p = ctx.p
    seq = py_trees.composites.Sequence
    find = SearchSlalom('Slalomu ara', ctx, p['search_timeout_s'])
    scan = []
    if p['scan_deg'] > 0.0:
        for name, offset in (('Sağa bak', -p['scan_deg']), ('Sola bak', p['scan_deg']),
                             ('Rotaya bak', 0.0)):
            scan += [FollowPathTo(name, ctx, look_goal(offset), p['scan_goal_timeout_s']),
                     Dwell(f'{name}: ölç', ctx, p['scan_dwell_s'])]
    approach = seq('Slaloma yaklaş', memory=True, children=[
        FollowPathTo('Giriş noktasına git', ctx, approach_goal, p['approach_timeout_s']),
        Dwell('Katmanları ölç', ctx, p['refine_s']),
    ])
    traverse = TraverseSlalom('Slalomdan geç', ctx, p['traverse_timeout_s'])
    steps = [find]
    if scan:
        steps.append(seq('Slalomu tara', memory=True, children=scan))
    return steps + [approach, traverse]


def create_tree(ctx):
    p = ctx.p
    seq = py_trees.composites.Sequence

    prepare = seq('Hazırlık', memory=True, children=[
        WaitForOdom('EKF bekle', ctx),
        *perception_on(ctx),
        EnsureVehicleMode('Mod + arm', ctx, p['vehicle_mode'], armed=True),
        CallSetBool('RC çıkışı aç', ctx, p['rc_output_enable_service']),
        FollowPathTo('Dalış', ctx, dive_goal('search_depth'), p['dive_timeout_s']),
    ])

    finish = [CancelMotion('Hareketi durdur', ctx)]
    if p['deactivate_perception_on_finish']:
        finish += perception_off(ctx)

    mission = seq('Slalom görevi', memory=True, children=[
        prepare, *slalom_steps(ctx), seq('Bitir', memory=True, children=finish),
    ])
    return py_trees.decorators.Timeout('Görev süresi', mission, p['mission_timeout_s'])


def main(args=None):
    run_mission('slalom_mission', DEFAULTS, SlalomContext, create_tree, 'SLALOM GÖREVİ', args)


if __name__ == '__main__':
    main()
