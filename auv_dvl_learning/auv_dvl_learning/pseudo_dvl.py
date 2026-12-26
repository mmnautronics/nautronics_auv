#!/usr/bin/env python3
"""Sanal DVL: egitilmis modelle hizi canli tahmin edip Odometry olarak yayinlar.

Girdileri bag_to_csv ile birebir ayni sekilde uretir: her adimda (8 Hz) son
adim araligindaki IMU ve PWM ortalamasi, son batarya olcumu, son 0.5 s'deki
derinlik degisim hizi. Son `window` adim modele verilir.
Cikti: /pseudo_dvl/odom (nav_msgs/Odometry), hiz base_link'te (FLU).
EKF'e DVL yerine bu verilir.
"""

import bisect
import collections
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState

from .gru_numpy import NumpyGRUModel


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Buffer:
    """Zaman sirali (t, deger listesi); eski kayitlar atilir."""

    def __init__(self, keep):
        self.keep = keep
        self.t, self.v = collections.deque(), collections.deque()

    def add(self, t, vals):
        if self.t and t < self.t[-1]:       # sim yeniden basladi
            self.t.clear()
            self.v.clear()
        self.t.append(t)
        self.v.append(vals)
        while self.t and self.t[0] < t - self.keep:
            self.t.popleft()
            self.v.popleft()

    def mean(self, t0, t1, max_age=0.3):
        ts = list(self.t)
        a, b = bisect.bisect_right(ts, t0), bisect.bisect_right(ts, t1)
        if a < b:
            return [sum(c) / (b - a) for c in zip(*list(self.v)[a:b])]
        return self.last(t1, max_age)

    def last(self, t, max_age):
        ts = list(self.t)
        i = bisect.bisect_right(ts, t) - 1
        return self.v[i] if i >= 0 and t - ts[i] <= max_age else None

    def slope(self, t0, t1):
        pts = [(q, v[0]) for q, v in zip(self.t, self.v) if t0 < q <= t1]
        if len(pts) < 3:
            return 0.0
        tm = sum(p[0] for p in pts) / len(pts)
        vm = sum(p[1] for p in pts) / len(pts)
        den = sum((p[0] - tm) ** 2 for p in pts)
        return sum((p[0] - tm) * (p[1] - vm) for p in pts) / den if den > 0 else 0.0


class PseudoDvl(Node):

    def __init__(self):
        super().__init__('pseudo_dvl')
        self.declare_parameter('model_path', '~/dvl_data/model/dvl_model.npz')
        self.declare_parameter('rate', 8.0)                 # egitim verisindeki DVL hizi
        self.declare_parameter('depth_topic', '/sim/depth/pose')
        self.declare_parameter('velocity_std', 0.03)        # EKF'e bildirilen belirsizlik [m/s]

        path = os.path.expanduser(self.get_parameter('model_path').value)
        self.model = NumpyGRUModel(path)
        self.imu = Buffer(2.0)
        self.pwm = Buffer(2.0)
        self.bat = Buffer(5.0)
        self.dep = Buffer(2.0)
        self.feats = collections.deque(maxlen=self.model.window)
        self.last_tick = None
        self.last_bat = None

        self.create_subscription(Imu, '/imu0', self.on_imu, 50)
        self.create_subscription(JointState, '/thrusters/pwm', self.on_pwm, 50)
        self.create_subscription(BatteryState, '/battery/status', self.on_bat, 10)
        self.create_subscription(PoseWithCovarianceStamped,
                                 self.get_parameter('depth_topic').value, self.on_depth, 20)
        self.pub = self.create_publisher(Odometry, '/pseudo_dvl/odom', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.tick)
        self.get_logger().info(f'Model yuklendi: {path} (pencere {self.model.window})')

    def on_imu(self, m):
        a, g, q = m.linear_acceleration, m.angular_velocity, m.orientation
        roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        self.imu.add(stamp(m), [a.x, a.y, a.z, g.x, g.y, g.z, roll, pitch])

    def on_pwm(self, m):
        self.pwm.add(stamp(m), [v if v > 0 else 1500.0 for v in m.position[:8]])

    def on_bat(self, m):
        self.bat.add(stamp(m), [m.voltage, m.current])

    def on_depth(self, m):
        self.dep.add(stamp(m), [m.pose.pose.position.z])

    def tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        t0, self.last_tick = self.last_tick, t
        if t0 is None or not 0.0 < t - t0 < 1.0:
            self.feats.clear()
            return
        i, p, b = self.imu.mean(t0, t), self.pwm.mean(t0, t), self.bat.last(t, 1.0)
        if i is None:
            self.feats.clear()
            self.get_logger().warn('Veri yok: /imu0', throttle_duration_sec=5.0)
            return
        if p is None:       # kopru yok: ArduSub'in RC zaman asimi iticileri durdurur
            p = [1500.0] * 8
            self.get_logger().warn('PWM yok: iticiler duruyor varsayildi',
                                   throttle_duration_sec=5.0)
        if b is None:       # batarya yavas degisir: son bilinen deger
            b = self.last_bat
            if b is None:
                self.feats.clear()
                self.get_logger().warn('Veri yok: /battery/status', throttle_duration_sec=5.0)
                return
        self.last_bat = b
        vals = dict(zip(['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'roll', 'pitch'], i))
        vals.update({f'pwm{k + 1}': p[k] for k in range(8)})
        vals.update(voltage=b[0], current=b[1], z_rate=self.dep.slope(t - 0.5, t))
        self.feats.append([vals[n] for n in self.model.inputs])
        if len(self.feats) < self.model.window:
            return

        u, v, w = self.model.predict(np.array(self.feats))
        var = float(self.get_parameter('velocity_std').value) ** 2
        out = Odometry()
        out.header.stamp = now.to_msg()
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.twist.twist.linear.x, out.twist.twist.linear.y = float(u), float(v)
        out.twist.twist.linear.z = float(w)
        out.twist.covariance[0] = out.twist.covariance[7] = out.twist.covariance[14] = var
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PseudoDvl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
