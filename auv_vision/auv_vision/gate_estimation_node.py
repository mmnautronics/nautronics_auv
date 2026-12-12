#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from auv_interfaces.msg import GateDetectionArray

from .gate_detect_config import GATE_PARTS_REGISTRY


from geometry_msgs.msg import PoseStamped

import cv2
import numpy as np


class GateEstimationNode(Node):
    def __init__(self):
        super().__init__("gate_estimation_node")
        



        self.subscriber = self.create_subscription(GateDetectionArray, "/yolo/detections", self.detection_callback, 10)
        self.publish_pose = self.create_publisher(PoseStamped, "/gate/pose", 10)

        self.publish_debug = self.create_publisher(GateDetectionArray, "/gate/detections_3d", 10)




        #PARAMETRELER
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('edge_margin_px', 3)
        self.declare_parameter('reject_m', 0.3)
        self.declare_parameter('kf_q', 0.002)

        



    def detection_callback(self, msg: GateDetectionArray):
        best_detections = {}
        edge_margin = 3.0
        
        for det in msg.detections:

            if det.confidence < self.min_confidence:
                continue

            if det.name not in GATE_PARTS_REGISTRY:
                continue

            if det.class_name in best_detections:
                if det.confidence <= best_detections[det.class_name]['det'].confidence:
                    continue



            height_reliable = (det.y1 > edge_margin) and (det.y2 < self.img_height - edge_margin)
            width_reliable = (det.x1 > edge_margin) and (det.x2 < self.img_width - edge_margin)



            best_detections[det.class_name] = {
            'det': det,
            'part_info': GATE_PARTS_REGISTRY[det.name],
            'height_reliable': height_reliable,
            'width_reliable': width_reliable,
        }
            
        # for name, data in zip(best_detections.keys, best_detections.values)():
        #     det = data['det']
        #     part_info = data['part_info']

        for name, data in best_detections.items():
            det = data['det']
            part_info = data['part_info']
            bbox_width = float(det.x2 - det.x1)
            bbox_height = float(det.y2 - det.y1)

            #Dört Köşe Koordinatları
            x1 = float(det.x1)
            y1 = float(det.y1)
            x2 = float(det.x2)
            y2 = float(det.y2)


            corners = [
                (x1, y1),  # Top Left
                (x2, y1),  # Top Right
                (x2, y2),  # Bottom Right
                (x1, y2)   # Bottom Left
            ]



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
                      
            









