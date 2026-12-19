#!/usr/bin/env python3
"""Depth (std_msgs/Float64) -> PoseWithCovarianceStamped for robot_localization.

The EKF fuses only z from this (pose0_config in ekf.yaml). The pose is in
odom with z up, so odom z = -depth: odom z = 0 is the water surface, and a
guidance goal at z = -0.5 means 0.5 m below the surface.

Input is in metres, up positive (negative underwater), as pixhawk_bridge2
publishes it:
  /baro_data   GLOBAL_POSITION_INT.relative_alt - ArduSub's own depth
               estimate from its pressure sensor. Sim: within 0.3 cm of Gazebo.
  /baro_data2  raw SCALED_PRESSURE2, surface-calibrated by the bridge.
               Sim: 9 cm offset, 12 cm noise - do not use there. On the real
               vehicle check which bus the Bar30 is on before choosing.

The input has no timestamp, so the message is stamped on arrival.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseWithCovarianceStamped

UNUSED_VARIANCE = 1e6   # x, y and attitude: not fused, see pose0_config


class DepthToPose(Node):
    def __init__(self):
        super().__init__('depth_to_pose')
        self.declare_parameter('input_topic', '/baro_data')
        self.declare_parameter('output_topic', '/depth/pose')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('depth_std', 0.02)        # [m]
        # Height of the pressure sensor above base_link [m]. Vehicle is level
        # in ALT_HOLD, so base_link z = sensor z - offset.
        self.declare_parameter('sensor_z_offset', 0.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = g('frame_id')
        self.variance = g('depth_std') ** 2
        self.offset = g('sensor_z_offset')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, g('output_topic'), 10)
        self.create_subscription(Float64, g('input_topic'), self.callback, 10)
        self.get_logger().info(
            f"{g('input_topic')} -> {g('output_topic')} (std {g('depth_std')} m)")

    def callback(self, msg):
        if not math.isfinite(msg.data):
            return
        out = PoseWithCovarianceStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame
        out.pose.pose.position.z = msg.data - self.offset
        out.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        for i in range(6):
            cov[i * 7] = UNUSED_VARIANCE
        cov[2 * 7] = self.variance          # z
        out.pose.covariance = cov
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DepthToPose()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
