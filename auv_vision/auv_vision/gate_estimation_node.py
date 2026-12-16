#!/usr/bin/env python3
"""YOLO kapı parçası tespitlerinden kapı merkezini ve yönünü odom'da tahmin eder.

/yolo/detections -> tek solvePnP (tüm parçalar) -> odom'a taşıma -> /gate/pose
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from auv_interfaces.msg import DetectionArray
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo

from utils.estimation_helper import (
    bbox_corners_px,
    best_detection_per_class,
    is_inside_image,
    part_corners_3d,
    solve_gate_pnp,
    transform_to_odom,
)

from .gate_detect_config import GATE_PARTS_REGISTRY

PART_CORNERS_3D = {}
for part_id, part in GATE_PARTS_REGISTRY.items():
    corners = part_corners_3d(part)
    PART_CORNERS_3D[str(part_id)] = corners
    PART_CORNERS_3D[part['name']] = corners

# TODO: Jacobian'dan gerçek kovaryans.
PLACEHOLDER_COV_CAM = np.diag([0.02 ** 2, 0.02 ** 2, 0.08 ** 2])


class GateEstimationNode(Node):

    def __init__(self):
        super().__init__('gate_estimation_node')
        self.declare_parameter('detections_topic', '/yolo/detections')
        self.declare_parameter('pose_topic', '/gate/pose')
        self.declare_parameter('camera_info_topic', '/camera/front/camera_info')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('min_confidence', 0.1)
        self.declare_parameter('edge_margin_px', 3.0)
        self.declare_parameter('tf_timeout_s', 0.05)
        # KF için (henüz kullanılmıyor)
        self.declare_parameter('reject_m', 0.3)
        self.declare_parameter('kf_q', 0.002)

        self.odom_frame = self.get_parameter('odom_frame').value
        self.min_confidence = self.get_parameter('min_confidence').value
        self.edge_margin = self.get_parameter('edge_margin_px').value
        self.tf_timeout = Duration(seconds=self.get_parameter('tf_timeout_s').value)

        # camera_info gelene kadar None
        self.K = None
        self.dist_coeffs = None
        self.img_width = None
        self.img_height = None

        # TF: odom <- base_link (EKF) <- kamera (robot_state_publisher)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        self.pose_pub = self.create_publisher(
            PoseStamped, self.get_parameter('pose_topic').value, 10)
        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value,
            self.camera_info_callback, 10)
        self.detection_sub = self.create_subscription(
            DetectionArray, self.get_parameter('detections_topic').value,
            self.detection_callback, 10)

    # ------------------------------------------------------------------ callbacks

    def camera_info_callback(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.img_width = msg.width
        self.img_height = msg.height

    def detection_callback(self, msg: DetectionArray):
        if self.img_width is None:
            self.get_logger().warn('camera_info bekleniyor.', throttle_duration_sec=2.0)
            return

        correspondences = self.build_correspondences(msg.detections)
        if correspondences is None:
            return
        obj_pts, img_pts = correspondences
        pnp = solve_gate_pnp(self.K, self.dist_coeffs, obj_pts, img_pts)
        if pnp is None:
            self.get_logger().warn('solvePnP başarısız.', throttle_duration_sec=2.0)
            return
        center_cam, R_cam_gate = pnp

        result = self.to_odom(msg.header, center_cam, PLACEHOLDER_COV_CAM, R_cam_gate)
        if result is None:
            return
        center_odom, cov_odom, yaw_odom = result

        # TODO 4.7: center_odom + cov_odom -> StaticPointKF, yaw_odom -> açı filtresi.
        self.publish_gate_pose(msg.header.stamp, center_odom, yaw_odom)

    # ------------------------------------------------------------------ adımlar

    def build_correspondences(self, detections):
        best = best_detection_per_class(detections, self.min_confidence, PART_CORNERS_3D)

        obj_pts, img_pts = [], []
        for name, det in best.items():
            corners_px = bbox_corners_px(det)
            if not is_inside_image(corners_px, self.img_width, self.img_height,
                                   self.edge_margin):
                continue
            obj_pts.append(PART_CORNERS_3D[name])
            img_pts.append(corners_px)

        if not obj_pts:
            return None
        return np.vstack(obj_pts), np.vstack(img_pts)

    def to_odom(self, header, center_cam, cov_cam, R_cam_gate):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.odom_frame, header.frame_id,
                Time.from_msg(header.stamp), timeout=self.tf_timeout)
        except TransformException as e:
            self.get_logger().warn(f'TF yok ({header.frame_id} -> {self.odom_frame}): {e}',
                                   throttle_duration_sec=2.0)
            return None

        q = tf.transform.rotation
        t = tf.transform.translation
        R_oc = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        t_oc = np.array([t.x, t.y, t.z])
        return transform_to_odom(R_oc, t_oc, center_cam, cov_cam, R_cam_gate)

    def publish_gate_pose(self, stamp, center_odom, yaw_odom):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.odom_frame
        pose.pose.position.x = float(center_odom[0])
        pose.pose.position.y = float(center_odom[1])
        pose.pose.position.z = float(center_odom[2])
        pose.pose.orientation.z = math.sin(yaw_odom / 2.0)
        pose.pose.orientation.w = math.cos(yaw_odom / 2.0)
        self.pose_pub.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = GateEstimationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
