import py_trees
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState

Status = py_trees.common.Status

PATH_TO = {
    'active': {
        State.PRIMARY_STATE_UNCONFIGURED: Transition.TRANSITION_CONFIGURE,
        State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_ACTIVATE,
    },
    'inactive': {
        State.PRIMARY_STATE_ACTIVE: Transition.TRANSITION_DEACTIVATE,
    },
}
GOAL_STATE = {'active': State.PRIMARY_STATE_ACTIVE, 'inactive': State.PRIMARY_STATE_INACTIVE}


class EnsureLifecycleState(py_trees.behaviour.Behaviour):

    def __init__(self, name, ctx, target_node, goal='active', timeout_s=30.0):
        super().__init__(name)
        if goal not in GOAL_STATE:
            raise ValueError(f'goal {goal!r} not in {sorted(GOAL_STATE)}')
        self.ctx = ctx
        self.target_node = target_node.rstrip('/')
        self.goal = goal
        self.timeout_s = timeout_s

    def setup(self, **kwargs):
        node = kwargs['node']
        self.ctx.setup(node)
        self.get_client = node.create_client(GetState, f'{self.target_node}/get_state')
        self.change_client = node.create_client(ChangeState, f'{self.target_node}/change_state')

    def initialise(self):
        self.start = self.ctx.now()
        self.future = None
        self.pending = None

    def update(self):
        if self.ctx.now() - self.start > self.timeout_s:
            self.feedback_message = f'{self.target_node}: zaman aşımı'
            return Status.FAILURE
        if self.future is not None:
            if not self.future.done():
                return Status.RUNNING
            result = self.future.result()
            self.future = None
            if self.pending == 'get':
                return self._on_state(result.current_state.id if result else None)
            if result is None or not result.success:
                self.feedback_message = f'{self.target_node}: geçiş reddedildi'
                return Status.FAILURE
        if not self.get_client.service_is_ready():
            self.feedback_message = f'{self.target_node}: servis bekleniyor'
            return Status.RUNNING
        self.future = self.get_client.call_async(GetState.Request())
        self.pending = 'get'
        return Status.RUNNING

    def _on_state(self, state_id):
        if state_id == GOAL_STATE[self.goal]:
            self.feedback_message = f'{self.target_node}: {self.goal}'
            self.ctx.log().info(f'{self.target_node} {self.goal}')
            return Status.SUCCESS
        transition = PATH_TO[self.goal].get(state_id)
        if transition is None:
            self.feedback_message = f'{self.target_node}: durum {state_id}, yol yok'
            return Status.FAILURE
        if not self.change_client.service_is_ready():
            return Status.RUNNING
        req = ChangeState.Request()
        req.transition.id = transition
        self.future = self.change_client.call_async(req)
        self.pending = 'change'
        self.feedback_message = f'{self.target_node}: geçiş {transition}'
        return Status.RUNNING
