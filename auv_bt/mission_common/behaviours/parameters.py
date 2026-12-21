import math

import py_trees
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters

Status = py_trees.common.Status


class SetRemoteDouble(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, target_node, param, value_fn, timeout_s=10.0):
        super().__init__(name)
        self.ctx = ctx
        self.target_node = target_node.rstrip('/')
        self.param = param
        self.value_fn = value_fn
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        node = kwargs['node']
        self.ctx.setup(node)
        self.client = node.create_client(SetParameters, f'{self.target_node}/set_parameters')

    def initialise(self):
        self.start = self.ctx.now()
        self.future = None
        self.value = None

    def update(self):
        if self.ctx.now() - self.start > self.timeout_s:
            self.feedback_message = f'{self.target_node}: zaman aşımı'
            return Status.FAILURE
        if self.future is not None:
            if not self.future.done():
                return Status.RUNNING
            result = self.future.result()
            if result is not None and result.results and result.results[0].successful:
                self.feedback_message = f'{self.param} = {self.value:.2f}'
                self.ctx.log().info(f'{self.target_node}: {self.feedback_message}')
                return Status.SUCCESS
            self.feedback_message = f'{self.param} reddedildi'
            return Status.FAILURE
        if not self.client.service_is_ready():
            self.feedback_message = f'{self.target_node}: servis bekleniyor'
            return Status.RUNNING
        value = self.value_fn(self.ctx)
        self.value = float('nan') if value is None else float(value)
        param = Parameter(name=self.param)
        param.value.type = ParameterType.PARAMETER_DOUBLE
        param.value.double_value = self.value
        self.future = self.client.call_async(SetParameters.Request(parameters=[param]))
        return Status.RUNNING


def heading_deg(ctx):
    return math.degrees(ctx.odom.yaw) if ctx.odom is not None else None
