import math
from collections import deque
from dataclasses import dataclass

from action_msgs.msg import GoalStatus
from auv_interfaces.action import FollowPath
from auv_interfaces.msg import VehicleStatus
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

from .gate_plan import Pose


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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


@dataclass
class GateEstimate:
    x: float
    y: float
    z: float
    yaw: float
    sigma_xy: float
    sigma_yaw: float
    received: float


class MissionContext:

    def __init__(self, params):
        self.p = params
        self.node = None
        self.odom = None
        self.odom_time = None
        self.vehicle = None
        self.vehicle_time = None
        self.gate = None
        self.gate_times = deque(maxlen=200)
        self.goal = None
        self.goal_seq = 0
        self.goal_handle = None
        self.goal_status = None
        self.goal_message = ''
        self.feedback = None
        self.plan = None
        self.search_heading = None

    def setup(self, node):
        if self.node is not None:
            return
        self.node = node
        node.create_subscription(Odometry, self.p['odom_topic'], self._on_odom, 10)
        node.create_subscription(VehicleStatus, self.p['vehicle_state_topic'],
                                 self._on_vehicle, 10)
        node.create_subscription(PoseWithCovarianceStamped, self.p['gate_pose_topic'],
                                 self._on_gate, 10)
        self.path_client = ActionClient(node, FollowPath, self.p['follow_path_action'])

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

    def _on_gate(self, msg):
        p = msg.pose.pose.position
        c = msg.pose.covariance
        now = self.now()
        self.gate = GateEstimate(p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation),
                                 math.sqrt(max(c[0] + c[7], 0.0)), math.sqrt(max(c[35], 0.0)),
                                 now)
        self.gate_times.append(now)

    def odom_fresh(self):
        return self.odom is not None and self.now() - self.odom_time < self.p['odom_timeout']

    def gate_rate(self):
        now = self.now()
        window = self.p['lock_window_s']
        return sum(1 for t in self.gate_times if now - t < window) / window

    def gate_locked(self):
        g = self.gate
        if g is None or self.now() - g.received > self.p['lock_max_age_s']:
            return False
        return (g.sigma_xy < self.p['lock_sigma_xy']
                and math.degrees(g.sigma_yaw) < self.p['lock_sigma_yaw_deg']
                and self.gate_rate() * self.p['lock_window_s'] >= self.p['lock_min_updates'])

    def gate_summary(self):
        g = self.gate
        if g is None:
            return 'kapı yok'
        return (f'kapı ({g.x:.2f}, {g.y:.2f}, {g.z:.2f}) yaw {math.degrees(g.yaw):.1f}° '
                f'σ {g.sigma_xy:.3f} m / {math.degrees(g.sigma_yaw):.1f}° '
                f'{self.gate_rate():.1f} Hz, {self.now() - g.received:.1f} s önce')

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
