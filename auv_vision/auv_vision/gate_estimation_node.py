#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from auv_interfaces.msg import DetectionArray
from sensor_msgs.msg import CameraInfo

from .gate_detect_config import GATE_PARTS_REGISTRY

GATE_PARTS_BY_NAME = {part['name']: part for part in GATE_PARTS_REGISTRY.values()}


from geometry_msgs.msg import PoseStamped

import cv2
import numpy as np

# 4.6 odom'a taşıma için
from rclpy.duration import Duration
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener


class GateEstimationNode(Node):
    def __init__(self):
        super().__init__("gate_estimation_node")
        



        self.subscriber = self.create_subscription(DetectionArray, "/yolo/detections", self.detection_callback, 10)
        self.publish_pose = self.create_publisher(PoseStamped, "/gate/pose", 10)

        self.publish_debug = self.create_publisher(DetectionArray, "/gate/detections_3d", 10)




        #PARAMETRELER
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('edge_margin_px', 3.0)
        self.declare_parameter('reject_m', 0.3)
        self.declare_parameter('kf_q', 0.002)
        self.declare_parameter('tf_timeout_s', 0.05)
        self.declare_parameter('camera_info_topic', '/camera/front/camera_info')

        self.min_confidence = self.get_parameter('min_confidence').value
        self.edge_margin = self.get_parameter('edge_margin_px').value

        self.K = None
        self.img_width = None
        self.img_height = None
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.camera_info_callback, 10)

        # TF: odom <- base_link (EKF) <- kamera (robot_state_publisher).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        



    def camera_info_callback(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.img_width = msg.width
        self.img_height = msg.height

    def detection_callback(self, msg: DetectionArray):
        if self.img_width is None:
            self.get_logger().warn('camera_info bekleniyor.', throttle_duration_sec=2.0)
            return

        best_detections = {}
        edge_margin = self.edge_margin

        for det in msg.detections:

            if det.confidence < self.min_confidence:
                continue

            if det.class_name not in GATE_PARTS_BY_NAME:
                continue

            if det.class_name in best_detections:
                if det.confidence <= best_detections[det.class_name]['det'].confidence:
                    continue



            x1 = det.bbox_center_x - det.bbox_width / 2.0
            x2 = det.bbox_center_x + det.bbox_width / 2.0
            y1 = det.bbox_center_y - det.bbox_height / 2.0
            y2 = det.bbox_center_y + det.bbox_height / 2.0

            height_reliable = (y1 > edge_margin) and (y2 < self.img_height - edge_margin)
            width_reliable = (x1 > edge_margin) and (x2 < self.img_width - edge_margin)



            best_detections[det.class_name] = {
            'det': det,
            'part_info': GATE_PARTS_BY_NAME[det.class_name],
            'height_reliable': height_reliable,
            'width_reliable': width_reliable,
        }
            
        # for name, data in zip(best_detections.keys, best_detections.values)():
        #     det = data['det']
        #     part_info = data['part_info']

        for name, data in best_detections.items():
            det = data['det']
            part_info = data['part_info']
            bbox_width = float(det.bbox_width)
            bbox_height = float(det.bbox_height)

            x1 = float(det.bbox_center_x - det.bbox_width / 2.0)
            y1 = float(det.bbox_center_y - det.bbox_height / 2.0)
            x2 = float(det.bbox_center_x + det.bbox_width / 2.0)
            y2 = float(det.bbox_center_y + det.bbox_height / 2.0)


            corners = [
                (x1, y1),  # Top Left
                (x2, y1),  # Top Right
                (x2, y2),  # Bottom Right
                (x1, y2)   # Bottom Left
            ]

        if not any(data['height_reliable'] and data['width_reliable']
                   for data in best_detections.values()):
            return

        # ------------------------------------------------------------------
        #   center_cam : np.array(3)    kapı merkezi (m)
        #   cov_cam    : np.array(3x3)  merkezin kovaryansı (m^2)
        #   R_cam_gate : np.array(3x3)  kapı çerçevesinden kameraya dönüş
        #                               (kapı çerçevesi: X sağ, Y aşağı, Z geçiş yönü)
        # MATH kısmı yazılınca aşağıdaki üç ÖRNEK satırı gerçek sonuçlarla değiştir.
        center_cam = np.array([0.0, 0.0, 5.0])
        cov_cam = np.diag([0.02 ** 2, 0.02 ** 2, 0.08 ** 2])  
        R_cam_gate = np.eye(3)                                

        result = self.to_odom(msg.header, center_cam, cov_cam, R_cam_gate)
        if result is None:
            return
        center_odom, cov_odom, yaw_odom = result

        # TODO 4.7: center_odom + cov_odom -> StaticPointKF, yaw_odom -> açı filtresi.
        # Filtre gelene kadar ham ölçüm yayınlanıyor.
        self.publish_gate_pose(msg.header.stamp, center_odom, yaw_odom)

    def to_odom(self, header, center_cam, cov_cam, R_cam_gate):

        odom_frame = self.get_parameter('odom_frame').value
        try:
            tf = self.tf_buffer.lookup_transform(
                odom_frame, header.frame_id,
                Time.from_msg(header.stamp),
                timeout=Duration(seconds=self.get_parameter('tf_timeout_s').value))
        except TransformException as e:
            self.get_logger().warn(f'TF yok ({header.frame_id} -> {odom_frame}): {e}',
                                   throttle_duration_sec=2.0)
            return None

        q = tf.transform.rotation
        t = tf.transform.translation
        R_oc = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()   # 3x3
        t_oc = np.array([t.x, t.y, t.z])                               # 3

        center_odom = R_oc @ center_cam + t_oc
        cov_odom = R_oc @ cov_cam @ R_oc.T
        pass_dir_odom = R_oc @ R_cam_gate[:, 2]
        yaw_odom = math.atan2(pass_dir_odom[1], pass_dir_odom[0])

        return center_odom, cov_odom, yaw_odom

    def publish_gate_pose(self, stamp, center_odom, yaw_odom):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = self.get_parameter('odom_frame').value
        pose.pose.position.x = float(center_odom[0])
        pose.pose.position.y = float(center_odom[1])
        pose.pose.position.z = float(center_odom[2])
        pose.pose.orientation.z = math.sin(yaw_odom / 2.0)
        pose.pose.orientation.w = math.cos(yaw_odom / 2.0)
        self.publish_pose.publish(pose)



#---
#MATH Node'una Publish kısmını ekle
#---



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
                      
            









