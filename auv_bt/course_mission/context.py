from gate_mission.context import GateContext
from slalom_mission.context import SlalomContext

SHARED = (
    'odom_topic', 'vehicle_state_topic', 'follow_path_action', 'mode_service', 'arm_service',
    'rc_output_enable_service', 'vehicle_mode', 'tick_hz', 'odom_timeout', 'side',
)
SKIP = ('mission_timeout_s', 'deactivate_perception_on_finish')


def flat_defaults(course, gate, slalom):
    out = dict(course)
    for prefix, defaults in (('gate', gate), ('slalom', slalom)):
        for key, value in defaults.items():
            if key not in SHARED and key not in SKIP:
                out[f'{prefix}.{key}'] = value
    return out


def split_params(params, prefix, defaults):
    sub = dict(defaults)
    for key in defaults:
        if f'{prefix}.{key}' in params:
            sub[key] = params[f'{prefix}.{key}']
    for key in SHARED:
        if key in params:
            sub[key] = params[key]
    return sub


class CourseContext:

    def __init__(self, params, gate_defaults, slalom_defaults):
        self.p = params
        self.gate = GateContext(split_params(params, 'gate', gate_defaults))
        self.slalom = SlalomContext(split_params(params, 'slalom', slalom_defaults))

    @property
    def node(self):
        return self.gate.node

    def setup(self, node):
        self.gate.setup(node)
        self.slalom.setup(node)

    def now(self):
        return self.gate.now()

    def log(self):
        return self.gate.log()

    def cancel_goal(self):
        for ctx in (self.gate, self.slalom):
            if ctx.node is not None:
                ctx.cancel_goal()
