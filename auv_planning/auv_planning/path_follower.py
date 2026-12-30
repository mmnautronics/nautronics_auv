#!/usr/bin/env python3
"""Path follower: nokta listesini duz cizgilerle takip eder.

waypoint_follower'daki PID'leri aynen kullanir; tek farki hedefi
parametrelerden degil, yol uzerindeki havuc noktasindan almasidir.

Etkinlestirildiginde yolun ilk noktasi aracin o anki konumu olur, sonra
`waypoints` listesindeki noktalar gelir. Ilk nokta aracin tam ustunde ve
daha derinde verilirse (or. [0, 0, -1]) arac once oldugu yerde dalar.

waypoints duz bir listedir: [x1, y1, z1, x2, y2, z2, ...] (odom, ENU, metre).
"""

import math
import threading
import time

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

from auv_interfaces.action import FollowPath
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from auv_planning.path import Path
from auv_planning.waypoint_follower import WaypointFollower, run, wrap_angle


class PathFollower(WaypointFollower):

    def __init__(self):
        super().__init__('path_follower')
        self.declare_parameter('waypoints', [0.0])      # [x1, y1, z1, x2, ...]
        self.declare_parameter('lookahead', 1.0)        # havuc mesafesi [m]
        self.declare_parameter('switch_radius', 0.5)    # siradaki noktaya gecis [m]
        self.declare_parameter('align_before_move', True)
        self.declare_parameter('align_tol_deg', 20.0)
        self.declare_parameter('feedback_rate', 5.0)
        self.path = None
        self.heading_mode = FollowPath.Goal.HEADING_PATH
        self.final_yaw = None
        self.active_goal = None
        self.following = False
        self.lock = threading.Lock()
        self.path_pub = self.create_publisher(
            PathMsg, '/path_follower/path',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.action_server = ActionServer(
            self, FollowPath, 'follow_path',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def is_enabled(self):
        return self.following or super().is_enabled()

    def on_enable(self):
        if self.following:
            return
        flat = [float(v) for v in self.p('waypoints')]
        if len(flat) < 3 or len(flat) % 3 != 0:
            self.get_logger().error(
                f'waypoints 3\'un kati uzunlukta olmali (x, y, z), {len(flat)} eleman var.')
            self.path = None
            return
        pts = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.start_path(pts, FollowPath.Goal.HEADING_PATH, None)
        x, y, z, _ = self.pose
        self.get_logger().info(
            f'Yol yuklendi: baslangic ({x:.2f}, {y:.2f}, {z:.2f}) + {len(pts)} nokta')
        for i, p in enumerate(pts, start=1):
            self.get_logger().info(f'  {i}: ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})')

    def publish_path(self, points):
        msg = PathMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        for x, y, z in points:
            pose = PoseStamped(header=msg.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def start_path(self, points, heading_mode, final_yaw):
        x, y, z, yaw = self.pose
        with self.lock:
            self.path = Path([(x, y, z)] + list(points), start_yaw=yaw)
            self.heading_mode = heading_mode
            self.final_yaw = final_yaw
            self.reached = False
            self.publish_path(self.path.points)

    def on_goal_reached(self):
        pass

    def stop_path(self, goal_handle):
        if self.active_goal is not goal_handle:
            return
        self.active_goal = None
        self.following = False
        with self.lock:
            self.path = None
            self.publish_path([])

    def get_target(self):
        finished = False
        with self.lock:
            if self.path is None:
                return None
            x, y, z, yaw = self.pose
            fixed = (self.heading_mode == FollowPath.Goal.HEADING_FIXED
                     and self.final_yaw is not None)
            align_tol = (math.radians(float(self.p('align_tol_deg')))
                         if self.p('align_before_move') and not fixed else None)
            cx, cy, cz, cyaw, event = self.path.update(
                x, y, z, yaw,
                lookahead=float(self.p('lookahead')),
                switch_radius=float(self.p('switch_radius')),
                tol_z=float(self.p('tol_z')),
                align_tol=align_tol)
            if self.final_yaw is not None and (fixed or self.path.done):
                cyaw = self.final_yaw
            if self.path.done and self.reached:
                self.path = None
                self.publish_path([])
                finished = True
        if event is not None:
            kind, i = event
            if kind == 'waypoint':
                self.get_logger().info(f'Nokta {i} gecildi, {i + 1}. noktaya gidiliyor.')
            else:
                self.get_logger().info(f'Son nokta ({i}) ulasildi.')
        if finished:
            self.following = False
            if self.active_goal is None:
                self.set_parameters([Parameter('enabled', value=False)])
                self.get_logger().info('GOREV TAMAM: tum noktalar gecildi, duruldu.')
            return None
        return cx, cy, cz, cyaw

    def odom_fresh(self):
        if self.last_odom_time is None:
            return False
        age = (self.get_clock().now() - self.last_odom_time).nanoseconds * 1e-9
        return age < float(self.p('odom_timeout'))

    def on_goal(self, goal):
        if not self.odom_fresh():
            self.get_logger().error('FollowPath reddedildi: odometri yok ya da eski.')
            return GoalResponse.REJECT
        if len(goal.waypoints) == 0:
            self.get_logger().error('FollowPath reddedildi: nokta yok.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def progress(self, path, final_yaw):
        x, y, z, yaw = self.pose
        end = path.points[-1]
        dist = math.sqrt((end[0] - x) ** 2 + (end[1] - y) ** 2 + (end[2] - z) ** 2)
        target_yaw = final_yaw if final_yaw is not None else path.heading
        yaw_err = abs(math.degrees(wrap_angle(target_yaw - yaw)))
        return dist, yaw_err

    def execute(self, goal_handle):
        goal = goal_handle.request
        points = [(p.x, p.y, p.z) for p in goal.waypoints]
        final_yaw = goal.final_yaw if goal.use_final_yaw else None
        self.active_goal = goal_handle
        self.start_path(points, goal.heading_mode, final_yaw)
        path = self.path
        self.following = True
        self.get_logger().info(
            f'FollowPath: {len(points)} nokta, son ({points[-1][0]:.2f}, {points[-1][1]:.2f}, '
            f'{points[-1][2]:.2f})'
            + (f', son yaw {math.degrees(final_yaw):.1f} deg' if final_yaw is not None else ''))

        result = FollowPath.Result()
        start = time.monotonic()
        period = 1.0 / float(self.p('feedback_rate'))
        while True:
            time.sleep(period)
            if self.active_goal is not goal_handle:
                result.message = 'Yeni hedefle degistirildi.'
                goal_handle.abort()
                return result
            dist, yaw_err = self.progress(path, final_yaw)
            result.distance_to_end, result.yaw_error_deg = dist, yaw_err
            if self.path is not path:
                self.active_goal = None
                result.success = True
                result.message = 'Rota takip edildi.'
                goal_handle.succeed()
                return result
            if goal_handle.is_cancel_requested:
                self.stop_path(goal_handle)
                result.message = 'Iptal edildi, duruldu.'
                goal_handle.canceled()
                return result
            feedback = FollowPath.Feedback()
            feedback.segment = path.seg + 1
            feedback.segments = path.n_segments
            feedback.distance_to_end = dist
            feedback.yaw_error_deg = yaw_err
            goal_handle.publish_feedback(feedback)
            if goal.timeout_s > 0.0 and time.monotonic() - start > goal.timeout_s:
                self.stop_path(goal_handle)
                result.message = f'Zaman asimi ({goal.timeout_s:.0f} s), duruldu.'
                goal_handle.abort()
                return result


def main(args=None):
    run(PathFollower, args)


if __name__ == '__main__':
    main()
