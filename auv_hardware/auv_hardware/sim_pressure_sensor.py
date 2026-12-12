#!/usr/bin/env python3

import math
import os
import random
import threading

os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseWithCovarianceStamped

import gz.transport13 as gz_transport
from gz.msgs10.odometry_pb2 import Odometry

UNUSED_VARIANCE = 1e6   # x, y and attitude in the depth pose: not measured


def rotate(q, v):
    """Rotate vector v by unit quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    vx, vy, vz = v
    # t = 2 * (q_vec x v)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    # v' = v + w * t + q_vec x t
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class SimPressureSensor(Node):

    def __init__(self):
        super().__init__('sim_pressure_sensor')

        self.declare_parameter('gz_topic', '/model/prototype_vehicle/odometry')
        self.declare_parameter('pressure_topic', '/sim/pressure')
        self.declare_parameter('depth_topic', '/sim/depth')
        self.declare_parameter('depth_pose_topic', '/sim/depth/pose')
        self.declare_parameter('depth_pose_frame', 'odom')
        self.declare_parameter('frame_id', 'pressure_sensor')
        self.declare_parameter('rate', 20.0)                 # [Hz]
        self.declare_parameter('fluid_density', 1000.0)      # [kg/m^3], matches Hydrodynamics
        self.declare_parameter('gravity', 9.80665)           # [m/s^2]
        self.declare_parameter('atmospheric_pressure', 101325.0)  # [Pa]
        self.declare_parameter('surface_z', 0.0)             # world z of the water surface [m]
        self.declare_parameter('sensor_offset', [0.0, 0.0, 0.0])  # in base_link [m]
        self.declare_parameter('noise_std', 0.01)            # depth noise [m]
        self.declare_parameter('bias', 0.0)                  # constant depth bias [m]

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame_id = g('frame_id')
        self.depth_pose_frame = g('depth_pose_frame')
        self.rho = float(g('fluid_density'))
        self.gravity = float(g('gravity'))
        self.p_atm = float(g('atmospheric_pressure'))
        self.surface_z = float(g('surface_z'))
        self.offset = tuple(float(v) for v in g('sensor_offset'))
        self.noise_std = float(g('noise_std'))
        self.bias = float(g('bias'))

        self.pressure_pub = self.create_publisher(FluidPressure, g('pressure_topic'), 10)
        self.depth_pub = self.create_publisher(Float64, g('depth_topic'), 10)
        self.depth_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, g('depth_pose_topic'), 10)

        # gz callbacks run on a gz-transport thread; hand off under a lock.
        self._lock = threading.Lock()
        self._latest = None   # (stamp_sec, stamp_nsec, position, quaternion)

        self._gz_node = gz_transport.Node()
        gz_topic = g('gz_topic')
        if not self._gz_node.subscribe(Odometry, gz_topic, self._on_gz_odom):
            self.get_logger().error(f"gz-transport subscribe failed on '{gz_topic}'")

        self.create_timer(1.0 / float(g('rate')), self._publish)
        self.get_logger().info(
            f"sim_pressure_sensor: '{gz_topic}' (gz) -> {g('pressure_topic')}, "
            f"{g('depth_topic')}, {g('depth_pose_topic')} @ {g('rate')} Hz, noise {self.noise_std} m")

    def _on_gz_odom(self, msg: Odometry):
        p = msg.pose.position
        o = msg.pose.orientation
        with self._lock:
            self._latest = (msg.header.stamp.sec, msg.header.stamp.nsec,
                            (p.x, p.y, p.z), (o.w, o.x, o.y, o.z))

    def _publish(self):
        with self._lock:
            latest = self._latest
        if latest is None:
            return
        sec, nsec, pos, quat = latest

        off = rotate(quat, self.offset)
        sensor_z = pos[2] + off[2]
        true_depth = max(0.0, self.surface_z - sensor_z)
        # Not clamped: a real sensor at the surface also reads a few mm either side.
        depth = true_depth + self.bias + random.gauss(0.0, self.noise_std)

        if not math.isfinite(depth):
            return

        pressure = FluidPressure()
        if sec or nsec:
            pressure.header.stamp.sec = sec
            pressure.header.stamp.nanosec = nsec
        else:
            pressure.header.stamp = self.get_clock().now().to_msg()
        stamp = pressure.header.stamp
        pressure.header.frame_id = self.frame_id
        pressure.fluid_pressure = self.p_atm + self.rho * self.gravity * depth
        pressure.variance = (self.rho * self.gravity * self.noise_std) ** 2
        self.pressure_pub.publish(pressure)

        self.depth_pub.publish(Float64(data=-depth))

        # base_link z = sensor z - (rotated) mount offset. Sim knows the true
        # attitude, so the offset is removed exactly even when pitched.
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.depth_pose_frame
        pose.pose.pose.position.z = self.surface_z - depth - off[2]
        pose.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        for i in range(6):
            cov[i * 7] = UNUSED_VARIANCE
        cov[2 * 7] = max(self.noise_std, 1e-3) ** 2
        pose.pose.covariance = cov
        self.depth_pose_pub.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = SimPressureSensor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
