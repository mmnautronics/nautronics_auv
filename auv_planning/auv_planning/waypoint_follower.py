#!/usr/bin/env python3
"""Waypoint follower for the Nautronics AUV.

Adim 2: sadece EKF'den durumu okur ve yazdirir. /cmd_vel yayinlamaz.

Konvansiyon: tum hesaplar ROS ENU/FLU'da yapilir (x ileri, y sol, z yukari,
pozitif yaw saat yonunun tersi). thruster_mixer angular.z'yi ters yorumladigi
icin isaret sadece publish_cmd() icinde cevrilir.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    """ENU quaternion -> yaw [rad], (-pi, pi]."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointFollower(Node):

    def __init__(self):
        super().__init__('waypoint_follower')

        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('rate', 20.0)        # kontrol dongusu [Hz]
        self.declare_parameter('enabled', False)    # Adim 2'de hep False

        odom_topic = self.get_parameter('odom_topic').value
        cmd_topic = self.get_parameter('cmd_topic').value
        rate = float(self.get_parameter('rate').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        self.pose = None    # (x, y, z, yaw)

        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)

        self.create_timer(1.0 / rate, self.control_step)
        self.create_timer(1.0, self.print_state)

        self.get_logger().info(
            f'waypoint_follower: {odom_topic} -> {cmd_topic} @ {rate} Hz, '
            f'enabled={self.enabled}')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, p.z, yaw)

    def control_step(self):
        if self.pose is None or not self.enabled:
            return
        # Adim 3'te PID buraya gelecek.

    def publish_cmd(self, surge, sway, heave, yaw_effort_enu):
        cmd = Twist()
        cmd.linear.x = float(surge)
        cmd.linear.y = float(sway)
        cmd.linear.z = float(heave)
        # thruster_mixer angular.z'nin pozitifini saat yonunde yorumluyor (ROS'un tersi)
        cmd.angular.z = -float(yaw_effort_enu)
        self.cmd_pub.publish(cmd)

    def print_state(self):
        if self.pose is None:
            self.get_logger().warn('Odometri bekleniyor...')
            return
        x, y, z, yaw = self.pose
        self.get_logger().info(
            f'x={x:7.2f}  y={y:7.2f}  z={z:6.2f}  yaw={math.degrees(yaw):7.1f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
