#!/usr/bin/env python3
"""Pixhawk (NED) ile EKF / Gazebo (ENU) yaw'ini ayni birimde yan yana basar.

    /current_attitude    geometry_msgs/Vector3, derece, NED (pixhawk_bridge2)
    /odometry/filtered   nav_msgs/Odometry, ENU (robot_localization)
    /odom                nav_msgs/Odometry, ENU (Gazebo ground truth, sadece sim)

Donusumler auv_control.angles'tan gelir; kontrol kodu da ayni fonksiyonlari
kullanmali. Dogru calisiyorsa uc ENU degeri birkac derece icinde ayni olur.
"""
import math

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node

from auv_control.angles import ned_yaw_to_enu, normalize_angle, yaw_from_quaternion


class YawConventionCheck(Node):
    def __init__(self):
        super().__init__('yaw_convention_check')
        self.pixhawk_ned = None
        self.ekf_enu = None
        self.gazebo_enu = None

        self.create_subscription(Vector3, '/current_attitude', self.on_pixhawk, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 10)
        self.create_subscription(Odometry, '/odom', self.on_gazebo, 10)
        self.create_timer(1.0, self.report)

    def on_pixhawk(self, msg):
        self.pixhawk_ned = math.radians(msg.z)

    def on_ekf(self, msg):
        q = msg.pose.pose.orientation
        self.ekf_enu = yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def on_gazebo(self, msg):
        q = msg.pose.pose.orientation
        self.gazebo_enu = yaw_from_quaternion(q.x, q.y, q.z, q.w)

    @staticmethod
    def fmt(angle):
        return '   --  ' if angle is None else f'{math.degrees(angle):7.1f}'

    def report(self):
        pixhawk_enu = None
        if self.pixhawk_ned is not None:
            pixhawk_enu = ned_yaw_to_enu(self.pixhawk_ned)

        diff = None
        if pixhawk_enu is not None and self.ekf_enu is not None:
            diff = normalize_angle(pixhawk_enu - self.ekf_enu)

        print(
            f'Pixhawk NED {self.fmt(self.pixhawk_ned)} | '
            f'Pixhawk->ENU {self.fmt(pixhawk_enu)} | '
            f'EKF ENU {self.fmt(self.ekf_enu)} | '
            f'Gazebo ENU {self.fmt(self.gazebo_enu)} | '
            f'fark (Pixhawk-EKF) {self.fmt(diff)}  [derece]'
        )


def main():
    rclpy.init()
    node = YawConventionCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
