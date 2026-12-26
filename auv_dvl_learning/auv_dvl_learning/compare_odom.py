#!/usr/bin/env python3
"""Iki EKF'nin konumunu Gazebo'nun gercek konumuyla (/odom) karsilastirir.

Olcum, sanal DVL 3 s boyunca yayin yaptiktan sonra, iki EKF icin ayni anda
baslar (oncesindeki EKF baslangic gecisi sayilmaz). Her 10 s'de yatay hatayi yazar:
  DVL-EKF   : gercek DVL ile EKF (referans)
  model-EKF : sanal DVL ile EKF
  model-DVL : iki EKF arasindaki fark (ayni cercevede, cerceve hatasindan bagimsiz)
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class CompareOdom(Node):

    def __init__(self):
        super().__init__('compare_odom')
        self.truth = None
        self.est = {}           # ad -> son konum
        self.start = {}         # ad -> (tahmin_0, gercek_0)
        self.t0 = None
        self.pseudo_since = None
        self.worst = {'DVL-EKF': 0.0, 'model-EKF': 0.0, 'model-DVL': 0.0}
        self.create_subscription(Odometry, '/odom', self.on_truth, 20)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: self.on_est('dvl', m), 20)
        self.create_subscription(Odometry, '/pseudo_dvl/filtered',
                                 lambda m: self.on_est('model', m), 20)
        self.create_subscription(Odometry, '/pseudo_dvl/odom', self.on_pseudo, 20)
        self.create_timer(10.0, self.report)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def xy(m):
        p = m.pose.pose.position
        return (p.x, p.y)

    def on_truth(self, m):
        self.truth = self.xy(m)

    def on_pseudo(self, m):
        if self.pseudo_since is None:
            self.pseudo_since = self.now()

    def on_est(self, name, m):
        self.est[name] = self.xy(m)
        ready = (self.pseudo_since is not None and self.now() - self.pseudo_since > 3.0
                 and self.truth is not None and len(self.est) == 2)
        if not self.start and ready:
            self.start = {k: (p, self.truth) for k, p in self.est.items()}
            self.t0 = self.now()

    def disp(self, name):
        (e0, _), e = self.start[name], self.est[name]
        return (e[0] - e0[0], e[1] - e0[1])

    def err_truth(self, name):
        _, g0 = self.start[name]
        d = self.disp(name)
        return math.hypot(d[0] - (self.truth[0] - g0[0]), d[1] - (self.truth[1] - g0[1]))

    def report(self):
        if self.truth is None or len(self.start) < 2:
            self.get_logger().info('Bekleniyor: iki EKF ciktisi ve 3 s sanal DVL yayini...')
            return
        dm, dd = self.disp('model'), self.disp('dvl')
        errs = {'DVL-EKF': self.err_truth('dvl'), 'model-EKF': self.err_truth('model'),
                'model-DVL': math.hypot(dm[0] - dd[0], dm[1] - dd[1])}
        for k, v in errs.items():
            self.worst[k] = max(self.worst[k], v)
        t = self.now() - self.t0
        self.get_logger().info(
            f't={t:5.0f} s  yatay hata: ' + '  '.join(
                f'{k} {v:.2f} m (en buyuk {self.worst[k]:.2f})' for k, v in errs.items()))


def main(args=None):
    rclpy.init(args=args)
    node = CompareOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
