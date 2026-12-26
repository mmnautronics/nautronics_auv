#!/usr/bin/env python3
"""Veri toplamak icin araci cesitli rastgele manevralarla surer.

Manevralar maneuvers.py'de: basamak, uzun sabit hiz, sinus, chirp, cember,
zigzag, ani ters yon, dalgali derinlik ve suzulme. Derinligi basit bir PI ile
tutar. Baslangic noktasi etrafindaki kutunun disina cikarsa merkeze geri surer.
Arac 35 dereceden fazla yatarsa motorlari birakip duzelmesini bekler.
Sure bitince kapanir.

Yalnizca simulasyon icin: konumu Gazebo'nun gercek degerinden (/odom) alir.
"""

import math
import random

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .maneuvers import Maneuvers, clamp


class Excitation(Node):

    def __init__(self):
        super().__init__('excitation')
        self.declare_parameter('duration', 600.0)   # [s], sim zamani
        self.declare_parameter('seed', 0)           # ayni seed = ayni hareket dizisi
        self.declare_parameter('max_surge', 0.2)    # /cmd_vel birimi, 0..1
        self.declare_parameter('max_sway', 0.2)
        self.declare_parameter('max_yaw', 0.1)
        self.declare_parameter('max_heave', 0.5)
        self.declare_parameter('box', 25.0)         # merkezden en cok uzaklik [m]
        self.declare_parameter('z_min', -1.5)       # en derin hedef [m]
        self.declare_parameter('z_max', -0.6)       # en sig hedef [m]

        self.man = Maneuvers(
            random.Random(int(self.p('seed'))),
            (float(self.p('max_surge')), float(self.p('max_sway')), float(self.p('max_yaw'))),
            (float(self.p('z_min')), float(self.p('z_max'))))
        self.pose = None            # (x, y, z, yaw)
        self.tilt = 0.0             # dikeyden sapma [derece]
        self.tilted = False
        self.odom_t = None
        self.center = None
        self.pwm_moved = False
        self.t_start = None
        self.t_wait = None
        self.returning = False
        self.finished = False
        self.z_int = 0.0
        self.last_cmd = (0.0, 0.0, 0.0)

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/thrusters/pwm', self.on_pwm, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self.step)

    def p(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, p.z, yaw)
        self.tilt = math.degrees(math.acos(clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0)))
        self.odom_t = self.now()

    def on_pwm(self, msg):
        if any(v > 0.0 and abs(v - 1500.0) > 20.0 for v in msg.position):
            self.pwm_moved = True

    def send(self, surge=0.0, sway=0.0, heave=0.0, yaw=0.0):
        cmd = Twist()
        cmd.linear.x, cmd.linear.y, cmd.linear.z = float(surge), float(sway), float(heave)
        cmd.angular.z = float(yaw)
        self.pub.publish(cmd)
        self.last_cmd = (float(surge), float(sway), float(yaw))

    def new_segment(self, t):
        self.man.new(t, self.last_cmd)
        self.get_logger().info(
            f'Manevra: {self.man.kind} ({self.man.end - t:.0f} s)')

    def step(self):
        t = self.now()
        if self.finished:
            self.send()
            return
        if self.pose is None or t - self.odom_t > 0.5:
            self.send()
            self.get_logger().warn('/odom bekleniyor...', throttle_duration_sec=5.0)
            return
        x, y, z, yaw = self.pose

        if self.t_start is not None and t - self.t_start > float(self.p('duration')):
            self.send()
            self.finished = True
            self.get_logger().info('Sure doldu, arac durduruldu.')
            self.create_timer(1.0, self.quit)
            return

        if self.tilt > 35.0 or (self.tilted and self.tilt > 10.0):
            self.tilted = True
            self.z_int = 0.0
            self.send()
            self.get_logger().warn(f'Arac {self.tilt:.0f} derece yatik, motorlar birakildi.',
                                   throttle_duration_sec=2.0)
            return
        self.tilted = False

        # Iticiler cevap verene kadar bekle: arm edilmemis araci kaydetme.
        if self.t_start is None:
            if not self.pwm_moved:
                self.send(surge=0.15)
                self.t_wait = self.t_wait or t
                if t - self.t_wait > 3.0:
                    self.get_logger().warn(
                        "Iticiler donmuyor. SITL terminalinde 'arm throttle' yazin.",
                        throttle_duration_sec=5.0)
                return
            self.t_start = t
            self.center = (x, y)
            self.get_logger().info(f'Basladi: {self.p("duration"):.0f} s, seed {self.p("seed")}')
            self.new_segment(t)

        # Kutu disina ciktiysa merkeze don (yariya gelene kadar).
        dx, dy = self.center[0] - x, self.center[1] - y
        dist = math.hypot(dx, dy)
        box = float(self.p('box'))
        if dist > box:
            self.returning = True
        elif self.returning and dist < 0.5 * box:
            self.returning = False
            self.new_segment(t)

        if self.returning:
            c, s = math.cos(yaw), math.sin(yaw)
            surge = float(self.p('max_surge')) * (c * dx + s * dy) / dist
            sway = float(self.p('max_sway')) * (-s * dx + c * dy) / dist
            yaw_cmd = 0.0
        else:
            if t > self.man.end:
                self.new_segment(t)
            surge, sway, yaw_cmd = self.man.command(t)

        err = self.man.depth(t) - z
        self.z_int = clamp(self.z_int + err * 0.05, -2.0, 2.0)
        lim = float(self.p('max_heave'))
        self.send(surge, sway, clamp(1.0 * err + 0.1 * self.z_int, -lim, lim), yaw_cmd)

    def quit(self):
        raise ExternalShutdownException()


def main(args=None):
    rclpy.init(args=args)
    node = Excitation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
