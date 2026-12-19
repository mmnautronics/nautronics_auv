#!/usr/bin/env python3
"""Waypoint follower for the Nautronics AUV.

Tek bir hedef noktaya (x, y, z, yaw) dort ayri PID ile gider. Hedef
parametrelerden okunur. path_follower bu sinifi miras alir ve hedefi
get_target() ile kendisi uretir.

Konvansiyon: tum hesaplar ROS ENU/FLU'da yapilir (x ileri, y sol, z yukari,
pozitif yaw saat yonunun tersi). thruster_mixer angular.z'yi ters yorumladigi
icin isaret sadece publish_cmd() icinde cevrilir.

Hedef ve kazanclar her kontrol adiminda parametrelerden okunur, yani
calisirken `ros2 param set /waypoint_follower <isim> <deger>` ile
degistirilebilir.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from auv_interfaces.msg import AxisDemand
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    """ENU quaternion -> yaw [rad], (-pi, pi]."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    """Aciyi (-pi, pi] araligina getirir. 350 deg hata -> -10 deg."""
    return math.atan2(math.sin(a), math.cos(a))


def world_to_body(dx, dy, yaw):
    """Odom cercevesindeki (dx, dy) farkini aracin govde eksenine cevirir.

    Donus: (ileri, sol) bileseni.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PID:
    """Basit PID.

    Turev terimi hatanin turevinden degil, olculen hizdan alinir
    (hedef sabitken d(hata)/dt = -hiz). EKF hizi zaten filtreledigi icin
    gurultulu hata farki almaktan daha temiz.
    """

    def __init__(self):
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def step(self, error, velocity, dt, kp, ki, kd, i_limit, out_limit):
        self.integral = clamp(self.integral + error * dt, -i_limit, i_limit)
        u = kp * error + ki * self.integral - kd * velocity
        return clamp(u, -out_limit, out_limit)


class Deadband:

    def __init__(self):
        self.inside = False

    def reset(self):
        self.inside = False

    def step(self, error, width):
        if width <= 0.0:
            self.inside = False
        elif self.inside and abs(error) > 2.0 * width:
            self.inside = False
        elif not self.inside and abs(error) < width:
            self.inside = True
        return self.inside


class WaypointFollower(Node):

    def __init__(self, node_name='waypoint_follower'):
        super().__init__(node_name)

        # Baglanti
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('output', 'axis_demand')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('axis_demand_topic', '/axis_demand')
        self.declare_parameter('rate', 20.0)            # [Hz]
        self.declare_parameter('odom_timeout', 0.5)     # [s]

        # Hedef (odom cercevesi, ENU). z negatif = su alti.
        self.declare_parameter('enabled', False)
        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', -1.0)
        self.declare_parameter('target_yaw_deg', 0.0)

        # Varis toleranslari
        self.declare_parameter('tol_xy', 0.3)           # [m]
        self.declare_parameter('tol_z', 0.2)            # [m]
        self.declare_parameter('tol_yaw_deg', 5.0)      # [deg]

        # Kazanclar. Cikis -1..1 arasi /cmd_vel degeri.
        self.declare_parameter('kp_xy', 0.3)
        self.declare_parameter('ki_xy', 0.02)
        self.declare_parameter('kd_xy', 0.3)
        self.declare_parameter('kp_z', 0.6)
        self.declare_parameter('ki_z', 0.1)
        self.declare_parameter('kd_z', 0.3)
        self.declare_parameter('kp_yaw', 0.3)           # rad hata basina
        self.declare_parameter('ki_yaw', 0.0)
        self.declare_parameter('kd_yaw', 0.0)           # 0.2 simde titresim yapti

        # Sinirlar
        self.declare_parameter('max_xy', 0.2)
        self.declare_parameter('max_z', 0.3)
        self.declare_parameter('max_yaw', 0.2)
        self.declare_parameter('i_limit', 2.0)          # integral siniri [hata*s]
        self.declare_parameter('depth_deadband', 0.03)
        self.declare_parameter('yaw_deadband_deg', 1.0)

        odom_topic = self.p('odom_topic')
        cmd_topic = self.p('cmd_topic')
        rate = float(self.p('rate'))
        self.dt_nominal = 1.0 / rate

        self.pose = None        # (x, y, z, yaw)       odom, ENU
        self.vel = None         # (vx, vy, vz, wz)     govde, FLU
        self.target = None      # (x, y, z, yaw)       son kullanilan hedef
        self.last_odom_time = None
        self.last_step_time = None
        self.was_enabled = False
        self.reached = False

        self.pid_fwd = PID()
        self.pid_left = PID()
        self.pid_z = PID()
        self.pid_yaw = PID()
        self.band_z = Deadband()
        self.band_yaw = Deadband()

        self.output = self.p('output')
        if self.output not in ('axis_demand', 'cmd_vel'):
            raise ValueError(f"output '{self.output}': axis_demand ya da cmd_vel olmali")
        if self.output == 'axis_demand':
            cmd_topic = self.p('axis_demand_topic')
            self.cmd_pub = self.create_publisher(AxisDemand, cmd_topic, 10)
        else:
            self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)

        self.create_timer(self.dt_nominal, self.control_step)
        self.create_timer(1.0, self.print_state)

        self.get_logger().info(
            f'{node_name}: {odom_topic} -> {cmd_topic} ({self.output}) @ {rate} Hz')

    def p(self, name):
        return self.get_parameter(name).value

    # ------------------------------------------------------------------ io

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, p.z, yaw)
        t = msg.twist.twist
        self.vel = (t.linear.x, t.linear.y, t.linear.z, t.angular.z)
        self.last_odom_time = self.get_clock().now()

    def publish_cmd(self, surge, sway, heave, yaw_effort_enu):
        if self.output == 'axis_demand':
            msg = AxisDemand()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.surge = float(surge)
            msg.sway = float(sway)
            msg.heave = float(heave)
            msg.yaw = float(yaw_effort_enu)
            self.cmd_pub.publish(msg)
            return
        cmd = Twist()
        cmd.linear.x = float(surge)
        cmd.linear.y = float(sway)
        cmd.linear.z = float(heave)
        # thruster_mixer angular.z'nin pozitifini saat yonunde yorumluyor (ROS'un tersi)
        cmd.angular.z = -float(yaw_effort_enu)
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.publish_cmd(0.0, 0.0, 0.0, 0.0)

    def reset_pids(self):
        for pid in (self.pid_fwd, self.pid_left, self.pid_z, self.pid_yaw):
            pid.reset()
        self.band_z.reset()
        self.band_yaw.reset()
        self.reached = False

    # ------------------------------------------------- alt siniflar degistirir

    def on_enable(self):
        """enabled false -> true gecisinde bir kez cagrilir."""

    def on_goal_reached(self):
        self.set_parameters([Parameter('enabled', value=False)])

    def get_target(self):
        """Bu adimin hedefi: (x, y, z, yaw_rad) ya da None (dur)."""
        return (float(self.p('target_x')), float(self.p('target_y')),
                float(self.p('target_z')), math.radians(float(self.p('target_yaw_deg'))))

    # ------------------------------------------------------------- control

    def is_enabled(self):
        return bool(self.p('enabled'))

    def control_step(self):
        enabled = self.is_enabled()
        now = self.get_clock().now()

        # Kapatildiginda bir kez dur komutu gonder.
        if not enabled:
            if self.was_enabled:
                self.stop()
                self.get_logger().info('Devre disi: dur komutu gonderildi.')
            self.was_enabled = False
            self.reset_pids()
            self.last_step_time = None
            return

        # Odometri yoksa ya da eskiyse aracin korlemesine gitmesine izin verme.
        if self.pose is None or self.last_odom_time is None:
            self.stop()
            return

        if not self.was_enabled:
            self.reset_pids()
            self.on_enable()
            self.get_logger().info('Etkin: hedefe gidiliyor.')
        self.was_enabled = True

        age = (now - self.last_odom_time).nanoseconds * 1e-9
        if age > float(self.p('odom_timeout')):
            self.stop()
            self.get_logger().warn(
                f'Odometri {age:.2f} s eski, duruldu.', throttle_duration_sec=2.0)
            return

        target = self.get_target()
        if target is None:
            self.stop()
            return
        self.target = target

        # dt: sim zamaninda olculen, makul aralikta.
        if self.last_step_time is None:
            dt = self.dt_nominal
        else:
            dt = (now - self.last_step_time).nanoseconds * 1e-9
            dt = clamp(dt, 1e-3, 5.0 * self.dt_nominal)
        self.last_step_time = now

        x, y, z, yaw = self.pose
        vx, vy, vz, wz = self.vel
        tx, ty, tz, tyaw = target

        # Hatalar
        ex_w = tx - x
        ey_w = ty - y
        e_fwd, e_left = world_to_body(ex_w, ey_w, yaw)
        e_z = tz - z
        e_yaw = wrap_angle(tyaw - yaw)

        i_lim = float(self.p('i_limit'))
        max_xy = float(self.p('max_xy'))

        surge = self.pid_fwd.step(
            e_fwd, vx, dt, self.p('kp_xy'), self.p('ki_xy'), self.p('kd_xy'), i_lim, max_xy)
        sway = self.pid_left.step(
            e_left, vy, dt, self.p('kp_xy'), self.p('ki_xy'), self.p('kd_xy'), i_lim, max_xy)
        if self.band_z.step(e_z, float(self.p('depth_deadband'))):
            self.pid_z.reset()
            heave = 0.0
        else:
            heave = self.pid_z.step(
                e_z, vz, dt, self.p('kp_z'), self.p('ki_z'), self.p('kd_z'), i_lim,
                float(self.p('max_z')))
        if self.band_yaw.step(e_yaw, math.radians(float(self.p('yaw_deadband_deg')))):
            self.pid_yaw.reset()
            yaw_eff = 0.0
        else:
            yaw_eff = self.pid_yaw.step(
                e_yaw, wz, dt, self.p('kp_yaw'), self.p('ki_yaw'), self.p('kd_yaw'), i_lim,
                float(self.p('max_yaw')))

        self.publish_cmd(surge, sway, heave, yaw_eff)

        dist = math.hypot(ex_w, ey_w)
        at_goal = (dist < float(self.p('tol_xy'))
                   and abs(e_z) < float(self.p('tol_z'))
                   and abs(math.degrees(e_yaw)) < float(self.p('tol_yaw_deg')))
        if at_goal and not self.reached:
            self.get_logger().info(
                f'HEDEFE VARILDI: mesafe {dist:.2f} m, dz {e_z:.2f} m, '
                f'dyaw {math.degrees(e_yaw):.1f} deg')
        self.reached = at_goal
        if at_goal:
            self.on_goal_reached()

    # ---------------------------------------------------------------- debug

    def print_state(self):
        if self.pose is None:
            self.get_logger().warn('Odometri bekleniyor...')
            return
        x, y, z, yaw = self.pose
        msg = f'x={x:6.2f} y={y:6.2f} z={z:5.2f} yaw={math.degrees(yaw):6.1f}'
        if self.p('enabled') and self.target is not None:
            tx, ty, tz, tyaw = self.target
            msg += (f' | hedef ({tx:.1f}, {ty:.1f}, {tz:.1f}, {math.degrees(tyaw):.0f})'
                    f' mesafe={math.hypot(tx - x, ty - y):.2f}')
        self.get_logger().info(msg)


def run(node_class, args=None):
    rclpy.init(args=args)
    node = node_class()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()   # cikarken araci durdur
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    run(WaypointFollower, args)


if __name__ == '__main__':
    main()
