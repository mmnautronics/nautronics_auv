#!/usr/bin/env python3
"""Gazebo ground truth (/odom) ile EKF (/odometry/filtered) karsilastirmasi.

Her saniye basar:
  - konum: iki kaynagin baslangictan beri yer degistirmesi ve aralarindaki fark
  - yaw: iki kaynagin mutlak yaw'i ve aralarindaki fark (ENU, derece)
  - kayma: konum hatasinin katedilen yola orani (%)

Baslangic referansi, IKI kaynaktan da mesaj geldigi ilk anda ayni anda alinir;
boylece EKF gec baslasa bile arac o arada hareket ettiyse hata sisirilmez.
EKF mutlak yaw kullandigi icin (ekf.yaml) iki cercevenin eksenleri ayni yone
bakar; yer degistirmeler dogrudan karsilastirilabilir.

    ros2 run auv_bringup compare_odometry.py
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from auv_control.angles import normalize_angle, yaw_from_quaternion

GAZEBO = 0
EKF = 1
MAX_STAMP_GAP_S = 0.2


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class CompareOdometry(Node):
    def __init__(self):
        super().__init__('compare_odometry')

        self.latest = [None, None]      # (t, (x, y, z), yaw)
        self.start = None               # [(x, y, z), (x, y, z)]
        self.prev_gazebo_pos = None
        self.distance = 0.0

        self.create_subscription(
            Odometry, '/odom', lambda m: self.callback(m, GAZEBO), 10)
        self.create_subscription(
            Odometry, '/odometry/filtered', lambda m: self.callback(m, EKF), 10)
        self.create_timer(1.0, self.report)

    def callback(self, msg, index):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        position = (p.x, p.y, p.z)
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.latest[index] = (stamp_to_sec(msg.header.stamp), position, yaw)

        if self.start is None and None not in self.latest:
            self.start = [self.latest[GAZEBO][1], self.latest[EKF][1]]
            self.prev_gazebo_pos = self.latest[GAZEBO][1]
            self.get_logger().info('Baslangic referansi alindi (iki kaynak birlikte).')

        if index == GAZEBO and self.prev_gazebo_pos is not None:
            self.distance += math.dist(position, self.prev_gazebo_pos)
            self.prev_gazebo_pos = position

    def displacement(self, index):
        current = self.latest[index][1]
        origin = self.start[index]
        return [current[i] - origin[i] for i in range(3)]

    def report(self):
        if self.start is None:
            self.get_logger().info(
                'Iki kaynaktan da mesaj bekleniyor (/odom, /odometry/filtered)...',
                throttle_duration_sec=5.0)
            return

        gap = abs(self.latest[GAZEBO][0] - self.latest[EKF][0])
        if gap > MAX_STAMP_GAP_S:
            self.get_logger().warn(
                f'Zaman damgalari {gap:.2f} s ayri; bu tur atlandi.',
                throttle_duration_sec=5.0)
            return

        gazebo = self.displacement(GAZEBO)
        ekf = self.displacement(EKF)
        error = math.dist(gazebo, ekf)
        error_xy = math.hypot(gazebo[0] - ekf[0], gazebo[1] - ekf[1])

        yaw_gz = self.latest[GAZEBO][2]
        yaw_ekf = self.latest[EKF][2]
        yaw_error = normalize_angle(yaw_gz - yaw_ekf)

        drift = f'{100.0 * error / self.distance:5.1f} %' if self.distance > 0.5 else '  --  '

        print(
            f'Gazebo {[round(v, 2) for v in gazebo]} | EKF {[round(v, 2) for v in ekf]}\n'
            f'  konum hatasi {error:6.3f} m (yatay {error_xy:6.3f} m) | '
            f'yol {self.distance:6.2f} m | kayma {drift}\n'
            f'  yaw Gazebo {math.degrees(yaw_gz):7.1f} | EKF {math.degrees(yaw_ekf):7.1f} | '
            f'yaw hatasi {math.degrees(yaw_error):6.2f} derece\n'
        )


def main():
    rclpy.init()
    node = CompareOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
