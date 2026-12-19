#!/usr/bin/env python3
import math

import py_trees
from gate_mission import gate_mission_bt as gate_bt
from mission_common.behaviours.motion import CancelMotion, dive_goal, FollowPathTo, WaitForOdom
from mission_common.behaviours.vehicle import CallSetBool, EnsureVehicleMode
from mission_common.context import MotionGoal
from mission_common.runner import run_mission
from slalom_mission import slalom_mission_bt as slalom_bt

from .context import CourseContext, flat_defaults

COURSE_DEFAULTS = {
    'odom_topic': '/odometry/filtered',
    'vehicle_state_topic': '/vehicle/state',
    'follow_path_action': '/follow_path',
    'mode_service': '/change_mode',
    'arm_service': '/arm',
    'rc_output_enable_service': '/rc_output/enable',
    'vehicle_mode': 'ALT_HOLD',
    'tick_hz': 10.0,
    'odom_timeout': 0.5,
    'side': 'survey',
    'transit_dist': 0.0,
    'transit_timeout_s': 60.0,
    'mission_timeout_s': 900.0,
    'deactivate_perception_on_finish': True,
}

DEFAULTS = flat_defaults(COURSE_DEFAULTS, gate_bt.DEFAULTS, slalom_bt.DEFAULTS)


def transit_goal(dist):
    def goal(ctx):
        o = ctx.odom
        if o is None:
            return None
        x, y = o.x + dist * math.cos(o.yaw), o.y + dist * math.sin(o.yaw)
        return MotionGoal([(x, y, ctx.p['search_depth'])], final_yaw=o.yaw)
    return goal


def gate_pass_deg(ctx):
    if ctx.plan is not None:
        return math.degrees(ctx.plan.pass_yaw)
    return math.degrees(ctx.odom.yaw) if ctx.odom is not None else None


def create_tree(course):
    p = course.p
    g, s = course.gate, course.slalom
    seq = py_trees.composites.Sequence

    prepare = seq('Hazırlık', memory=True, children=[
        WaitForOdom('EKF bekle', g),
        *gate_bt.perception_on(g),
        EnsureVehicleMode('Mod + arm', g, p['vehicle_mode'], armed=True),
        CallSetBool('RC çıkışı aç', g, p['rc_output_enable_service']),
        FollowPathTo('Dalış', g, dive_goal('search_depth'), g.p['dive_timeout_s']),
    ])

    gate = seq('Kapı', memory=True, children=gate_bt.gate_steps(g))

    handoff = [*gate_bt.perception_off(g), *slalom_bt.perception_on(s, g, gate_pass_deg)]
    if p['transit_dist'] > 0.0:
        handoff.append(FollowPathTo('Slaloma ilerle', s, transit_goal(p['transit_dist']),
                                    p['transit_timeout_s']))
    handoff.append(FollowPathTo('Slalom derinliği', s, dive_goal('search_depth'),
                                s.p['dive_timeout_s']))
    switch = seq('Kapıdan slaloma geçiş', memory=True, children=handoff)

    slalom = seq('Slalom', memory=True, children=slalom_bt.slalom_steps(s))

    finish = [CancelMotion('Hareketi durdur', s)]
    if p['deactivate_perception_on_finish']:
        finish += slalom_bt.perception_off(s)

    mission = seq('Kapı + slalom', memory=True, children=[
        prepare, gate, switch, slalom, seq('Bitir', memory=True, children=finish),
    ])
    return py_trees.decorators.Timeout('Görev süresi', mission, p['mission_timeout_s'])


def make_context(params):
    return CourseContext(params, gate_bt.DEFAULTS, slalom_bt.DEFAULTS)


def main(args=None):
    run_mission('course_mission', DEFAULTS, make_context, create_tree, 'KAPI + SLALOM GÖREVİ',
                args)


if __name__ == '__main__':
    main()
