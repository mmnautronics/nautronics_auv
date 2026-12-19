from dataclasses import dataclass

from action_msgs.msg import GoalStatus
from auv_interfaces.action import FollowPath
from auv_interfaces.msg import VehicleStatus
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

from .geometry import Pose, yaw_of


@dataclass
class MotionGoal:
    points: list
    final_yaw: float = None
    fixed_heading: bool = True
    timeout_s: float = 0.0

    @property
    def end(self):
        x, y, z = self.points[-1]
        return Pose(x, y, z, self.final_yaw if self.final_yaw is not None else 0.0)


class MissionContext:

    def __init__(self, params):
        self.p = params
        self.node = None
        self.odom = None
        self.odom_time = None
        self.vehicle = None
        self.vehicle_time = None
        self.goal = None
        self.goal_seq = 0
        self.goal_handle = None
        self.goal_status = None
        self.goal_message = ''
        self.feedback = None
        self.search_heading = None

    def setup(self, node):
        if self.node is not None:
            return
        self.node = node
        node.create_subscription(Odometry, self.p['odom_topic'], self._on_odom, 10)
        node.create_subscription(VehicleStatus, self.p['vehicle_state_topic'],
                                 self._on_vehicle, 10)
        clients = node.__dict__.setdefault('_follow_path_clients', {})
        name = self.p['follow_path_action']
        if name not in clients:
            clients[name] = ActionClient(node, FollowPath, name)
        self.path_client = clients[name]
        self.setup_task(node)

    def setup_task(self, node):
        pass

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def log(self):
        return self.node.get_logger()

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom = Pose(p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation))
        self.odom_time = self.now()

    def _on_vehicle(self, msg):
        self.vehicle = msg
        self.vehicle_time = self.now()

    def odom_fresh(self):
        return self.odom is not None and self.now() - self.odom_time < self.p['odom_timeout']

    def path_server_ready(self):
        return self.path_client.server_is_ready()

    def send_goal(self, goal):
        msg = FollowPath.Goal()
        msg.waypoints = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in goal.points]
        msg.heading_mode = (FollowPath.Goal.HEADING_FIXED if goal.fixed_heading
                            else FollowPath.Goal.HEADING_PATH)
        msg.use_final_yaw = goal.final_yaw is not None
        msg.final_yaw = float(goal.final_yaw or 0.0)
        msg.timeout_s = float(goal.timeout_s)
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal = goal
        self.goal_handle = None
        self.goal_status = 'PENDING'
        self.goal_message = ''
        self.feedback = None
        future = self.path_client.send_goal_async(
            msg, feedback_callback=lambda fb, seq=seq: self._on_feedback(fb, seq))
        future.add_done_callback(lambda f, seq=seq: self._on_goal_response(f, seq))

    def _on_feedback(self, feedback_msg, seq):
        if seq == self.goal_seq:
            self.feedback = feedback_msg.feedback

    def _on_goal_response(self, future, seq):
        if seq != self.goal_seq:
            return
        handle = future.result()
        if handle is None or not handle.accepted:
            self.goal_status = 'REJECTED'
            self.goal_message = 'path_follower hedefi reddetti'
            return
        self.goal_handle = handle
        self.goal_status = 'ACTIVE'
        handle.get_result_async().add_done_callback(
            lambda f, seq=seq: self._on_result(f, seq))

    def _on_result(self, future, seq):
        if seq != self.goal_seq:
            return
        response = future.result()
        ok = response.status == GoalStatus.STATUS_SUCCEEDED and response.result.success
        self.goal_status = 'SUCCEEDED' if ok else 'FAILED'
        self.goal_message = response.result.message

    def cancel_goal(self):
        handle, status = self.goal_handle, self.goal_status
        self.goal_seq += 1
        self.goal = None
        self.goal_status = None
        if handle is not None and status == 'ACTIVE':
            handle.cancel_goal_async()
