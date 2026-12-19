import py_trees
from auv_interfaces.srv import SetVehicleMode
from std_srvs.srv import SetBool

Status = py_trees.common.Status


class EnsureVehicleMode(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, mode='ALT_HOLD', armed=True, retry_s=1.0, timeout_s=30.0):
        super().__init__(name)
        self.ctx = ctx
        self.mode = mode
        self.armed = armed
        self.retry_s = retry_s
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        node = kwargs['node']
        self.ctx.setup(node)
        self.mode_client = node.create_client(SetVehicleMode, self.ctx.p['mode_service'])
        self.arm_client = node.create_client(SetBool, self.ctx.p['arm_service'])

    def initialise(self):
        self.start = self.ctx.now()
        self.last_try = None

    def update(self):
        now = self.ctx.now()
        v = self.ctx.vehicle
        fresh = v is not None and now - self.ctx.vehicle_time < 2.0
        if fresh and v.mode == self.mode and v.is_armed == self.armed:
            self.feedback_message = f'{v.mode}, armed={v.is_armed}'
            self.ctx.log().info(f'Araç {v.mode}, armed={v.is_armed}')
            return Status.SUCCESS
        if now - self.start > self.timeout_s:
            self.feedback_message = (f'zaman aşımı: {v.mode if v else "durum yok"}, '
                                     f'armed={v.is_armed if v else None}')
            return Status.FAILURE
        if self.last_try is None or now - self.last_try > self.retry_s:
            self.last_try = now
            if (not fresh or v.mode != self.mode) and self.mode_client.service_is_ready():
                self.mode_client.call_async(SetVehicleMode.Request(mode_name=self.mode))
            if (not fresh or v.is_armed != self.armed) and self.arm_client.service_is_ready():
                self.arm_client.call_async(SetBool.Request(data=self.armed))
        self.feedback_message = 'mod/arm bekleniyor'
        return Status.RUNNING


class CallSetBool(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, service, value=True, retry_s=1.0, timeout_s=15.0):
        super().__init__(name)
        self.ctx = ctx
        self.service = service
        self.value = value
        self.retry_s = retry_s
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        node = kwargs['node']
        self.ctx.setup(node)
        self.client = node.create_client(SetBool, self.service)

    def initialise(self):
        self.start = self.ctx.now()
        self.future = None
        self.last_try = None

    def update(self):
        now = self.ctx.now()
        if self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            if result is not None and result.success:
                self.feedback_message = result.message
                self.ctx.log().info(f'{self.service}: {result.message}')
                return Status.SUCCESS
            self.feedback_message = result.message if result else 'yanıt yok'
        if now - self.start > self.timeout_s:
            return Status.FAILURE
        if (self.future is None and self.client.service_is_ready()
                and (self.last_try is None or now - self.last_try > self.retry_s)):
            self.last_try = now
            self.future = self.client.call_async(SetBool.Request(data=self.value))
        return Status.RUNNING
