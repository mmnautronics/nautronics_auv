#!/usr/bin/env python3
"""YOLO kapı parçası tespitlerinden kapı merkezini ve yönünü odom'da tahmin eder (Lifecycle Node).

/yolo/detections -> tek solvePnP (tüm parçalar) -> odom'a taşıma -> KF -> /gate/pose
"""

import math

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.duration import Duration
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from auv_interfaces.msg import DetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import CameraInfo

from utils.estimation_helper import (
    bbox_corners_px,
    best_detection_per_class,
    gate_measurement_odom,
    is_inside_image,
    part_corners_3d,
    pose_covariance,
    solve_gate_pose,
)
from utils.gate_filter import StaticGateKF

from .gate_detect_config import GATE_PARTS_REGISTRY

PART_CORNERS_3D = {}
for part_id, part in GATE_PARTS_REGISTRY.items():
    corners = part_corners_3d(part)
    PART_CORNERS_3D[str(part_id)] = (part['name'], corners)
    PART_CORNERS_3D[part['name']] = (part['name'], corners)

ROLL_PITCH_VAR = 1e-4


class GateEstimationNode(LifecycleNode):

    def __init__(self):
        super().__init__('gate_estimation_node')

        # Parametreleri tanımla (değerler on_configure aşamasında okunur)
        self.declare_parameter('detections_topic', '/yolo/detections')
        self.declare_parameter('pose_topic', '/gate/pose')
        self.declare_parameter('raw_pose_topic', '/gate/pose_raw')
        self.declare_parameter('camera_info_topic', '/camera/front/camera_info')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('min_confidence', 0.1)
        self.declare_parameter('edge_margin_px', 3.0)
        self.declare_parameter('tf_timeout_s', 0.05)
        self.declare_parameter('max_reproj_rmse_px', 10.0)
        self.declare_parameter('min_parts', 2)
        self.declare_parameter('face_offset_m', 0.0381)
        self.declare_parameter('sigma_min_px', 1.0)
        self.declare_parameter('meas_cov_scale', 4.0)
        self.declare_parameter('kf_q', 1e-4)
        self.declare_parameter('kf_q_yaw', 1e-4)
        self.declare_parameter('kf_gate_chi2', 18.47)
        self.declare_parameter('kf_max_rejects', 10)

        # Çalışma zamanı parametreleri
        self.odom_frame = None
        self.min_confidence = None
        self.edge_margin = None
        self.tf_timeout = None
        self.max_reproj_rmse = None
        self.min_parts = None
        self.face_offset = None
        self.sigma_min_px = None
        self.meas_cov_scale = None
        self.kf = None

        # Kamera kalibrasyon verileri
        self.K = None
        self.dist_coeffs = None
        self.img_width = None
        self.img_height = None

        # ROS kaynakları
        self.tf_buffer = None
        self.tf_listener = None
        self.pose_pub = None
        self.raw_pose_pub = None
        self.camera_info_sub = None
        self.detection_sub = None

        self._is_active = False

    # ------------------------------------------------------------------ lifecycle geçişleri

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info('Yapılandırılıyor (on_configure)...')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.min_confidence = self.get_parameter('min_confidence').value
        self.edge_margin = self.get_parameter('edge_margin_px').value
        self.tf_timeout = Duration(seconds=self.get_parameter('tf_timeout_s').value)
        self.max_reproj_rmse = self.get_parameter('max_reproj_rmse_px').value
        self.min_parts = self.get_parameter('min_parts').value
        self.face_offset = self.get_parameter('face_offset_m').value
        self.sigma_min_px = self.get_parameter('sigma_min_px').value
        self.meas_cov_scale = self.get_parameter('meas_cov_scale').value
        self.kf = StaticGateKF(
            q_pos=self.get_parameter('kf_q').value,
            q_yaw=self.get_parameter('kf_q_yaw').value,
            gate_chi2=self.get_parameter('kf_gate_chi2').value,
            max_rejects=self.get_parameter('kf_max_rejects').value,
        )

        pose_topic = self.get_parameter('pose_topic').value
        raw_pose_topic = self.get_parameter('raw_pose_topic').value
        camera_info_topic = self.get_parameter('camera_info_topic').value
        detections_topic = self.get_parameter('detections_topic').value

        # Kamera bilgisini sıfırla
        self.K = None
        self.dist_coeffs = None
        self.img_width = None
        self.img_height = None

        # TF: odom <- base_link (EKF) <- kamera (robot_state_publisher)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        # Lifecycle publisher (on_activate çağrılana kadar mesaj yayınlamaz)
        self.pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, pose_topic, 10)
        self.raw_pose_pub = self.create_lifecycle_publisher(
            PoseWithCovarianceStamped, raw_pose_topic, 10)

        # Subscriber'ları oluştur
        self.camera_info_sub = self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback, 10
        )
        self.detection_sub = self.create_subscription(
            DetectionArray, detections_topic, self.detection_callback, 10
        )

        self.get_logger().info('Yapılandırma tamamlandı.')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info('Aktifleştiriliyor (on_activate)...')
        self._is_active = True
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info('Pasifleştiriliyor (on_deactivate)...')
        self._is_active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info('Temizleniyor (on_cleanup)...')
        self._destroy_resources()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info('Kapatılıyor (on_shutdown)...')
        self._destroy_resources()
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().error('Lifecycle hatası oluştu, kaynaklar temizleniyor...')
        self._destroy_resources()
        return TransitionCallbackReturn.SUCCESS

    def _destroy_resources(self):
        self._is_active = False

        if self.detection_sub is not None:
            self.destroy_subscription(self.detection_sub)
            self.detection_sub = None

        if self.camera_info_sub is not None:
            self.destroy_subscription(self.camera_info_sub)
            self.camera_info_sub = None

        if self.pose_pub is not None:
            self.destroy_lifecycle_publisher(self.pose_pub)
            self.pose_pub = None

        if self.raw_pose_pub is not None:
            self.destroy_lifecycle_publisher(self.raw_pose_pub)
            self.raw_pose_pub = None

        if self.tf_listener is not None:
            if hasattr(self.tf_listener, 'unregister'):
                self.tf_listener.unregister()
            self.tf_listener = None

        self.tf_buffer = None
        self.kf = None
        self.K = None
        self.dist_coeffs = None
        self.img_width = None
        self.img_height = None

    # ------------------------------------------------------------------ callbacks

    def camera_info_callback(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.img_width = msg.width
        self.img_height = msg.height

    def detection_callback(self, msg: DetectionArray):
        if not self._is_active:
            return

        if self.img_width is None:
            self.get_logger().warn('camera_info bekleniyor.', throttle_duration_sec=2.0)
            return

        observations = self.build_observations(msg.detections)
        if len(observations) < self.min_parts:
            return
        pose = solve_gate_pose(observations, self.K, self.dist_coeffs,
                               max_rmse_px=self.max_reproj_rmse, min_parts=self.min_parts,
                               face_offset_m=self.face_offset)
        if pose is None:
            self.get_logger().debug(
                f'{len(observations)} parça ile tutarlı çözüm yok '
                f'(reproj > {self.max_reproj_rmse} px), kare atlandı')
            return

        tf = self.lookup_odom_tf(msg.header)
        if tf is None:
            return
        R_oc, t_oc = tf

        cov_cam, _ = pose_covariance(
            self.K, self.dist_coeffs, pose['object_points'], pose['image_points'],
            pose['center'], pose['R'], self.sigma_min_px)
        z, R_z = gate_measurement_odom(R_oc, t_oc, pose['center'], pose['R'], cov_cam)
        R_z = self.meas_cov_scale * R_z
        self.publish_gate_pose(self.raw_pose_pub, msg.header.stamp, z, R_z)

        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if not self.kf.update(z, R_z, stamp):
            self.get_logger().debug(
                f'Ölçüm filtreyle tutarsız (d2={self.kf.last_d2:.1f}), reddedildi')
            return
        self.publish_gate_pose(self.pose_pub, msg.header.stamp, self.kf.x, self.kf.P)

    # ------------------------------------------------------------------ adımlar

    def build_observations(self, detections):
        best = best_detection_per_class(detections, self.min_confidence, PART_CORNERS_3D)

        observations = []
        for class_name, det in best.items():
            corners_px = bbox_corners_px(det)
            if not is_inside_image(
                corners_px, self.img_width, self.img_height, self.edge_margin
            ):
                continue
            part_name, corners_3d = PART_CORNERS_3D[class_name]
            observations.append((part_name, corners_3d, corners_px))
        return observations

    def lookup_odom_tf(self, header):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.odom_frame,
                header.frame_id,
                Time.from_msg(header.stamp),
                timeout=self.tf_timeout,
            )
        except TransformException as e:
            self.get_logger().warn(
                f'TF yok ({header.frame_id} -> {self.odom_frame}): {e}',
                throttle_duration_sec=2.0,
            )
            return None

        q = tf.transform.rotation
        t = tf.transform.translation
        R_oc = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        t_oc = np.array([t.x, t.y, t.z])
        return R_oc, t_oc

    def publish_gate_pose(self, publisher, stamp, x, P):
        if publisher is None or not publisher.is_activated:
            return

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.pose.pose.position.x = float(x[0])
        msg.pose.pose.position.y = float(x[1])
        msg.pose.pose.position.z = float(x[2])
        msg.pose.pose.orientation.z = math.sin(x[3] / 2.0)
        msg.pose.pose.orientation.w = math.cos(x[3] / 2.0)

        cov = np.zeros((6, 6))
        cov[:3, :3] = P[:3, :3]
        cov[:3, 5] = P[:3, 3]
        cov[5, :3] = P[3, :3]
        cov[5, 5] = P[3, 3]
        cov[3, 3] = cov[4, 4] = ROLL_PITCH_VAR
        msg.pose.covariance = cov.ravel().tolist()
        publisher.publish(msg)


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
