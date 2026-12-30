#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from auv_interfaces.msg import DetectionArray, SlalomLayers
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from utils.estimation_helper import bbox_corners_px, best_detection_per_class, is_inside_image
from utils.mission_map import part_position, PartSightings, rough_part_position, Trail

from .gate_detect_config import GATE_PARTS_REGISTRY

PARTS = {part['name']: part for part in GATE_PARTS_REGISTRY.values()}
CLASS_TO_PART = {str(i): part['name'] for i, part in GATE_PARTS_REGISTRY.items()}
CLASS_TO_PART.update({name: name for name in PARTS})
LABELS = {
    'gate_left_leg': 'sol ayak',
    'gate_survey_img': 'survey resmi',
    'gate_divider': 'orta direk',
    'gate_sar_img': 'sar resmi',
    'gate_right_leg': 'sag ayak',
}

GREEN = (0.1, 0.9, 0.3)
ORANGE = (1.0, 0.6, 0.1)
GREY = (0.6, 0.6, 0.6)
RED = (1.0, 0.1, 0.1)
WHITE = (1.0, 1.0, 1.0)
CYAN = (0.2, 0.8, 1.0)
YELLOW = (1.0, 0.95, 0.1)
PIPE_Z = (-0.5, -1.4)

SENSOR_QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MissionMap(Node):

    def __init__(self):
        super().__init__('mission_map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('camera_info_topic', '/camera/front/camera_info')
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('visible_hold_s', 1.0)
        self.declare_parameter('rate', 5.0)
        self.frame = self.get_parameter('odom_frame').value
        self.min_confidence = self.get_parameter('min_confidence').value
        self.hold = self.get_parameter('visible_hold_s').value

        self.K = None
        self.dist = []
        self.img_size = None
        self.odom = None
        self.path = []
        self.reset_map()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.pub = self.create_publisher(MarkerArray, '/mission_map/markers', LATCHED_QOS)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_camera_info, SENSOR_QOS)
        self.create_subscription(DetectionArray, '/yolo/detections', self.on_detections, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/gate/pose', self.on_gate, 10)
        self.create_subscription(SlalomLayers, '/slalom/layers', self.on_layers, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(Path, '/path_follower/path', self.on_path, LATCHED_QOS)
        self.create_service(Trigger, '/mission_map/clear', self.on_clear)
        self.create_timer(1.0 / self.get_parameter('rate').value, self.publish)
        self.get_logger().info('Görev haritası hazır: /mission_map/markers')

    def reset_map(self):
        self.parts = {name: PartSightings() for name in PARTS}
        self.waiting = []
        self.gate = None
        self.layers = None
        self.layers_received = 0.0
        self.trail = Trail()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_clear(self, request, response):
        self.reset_map()
        response.success = True
        response.message = 'harita silindi'
        return response

    def on_camera_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = list(msg.d)
        self.img_size = (msg.width, msg.height)

    def on_odom(self, msg):
        self.odom = msg.pose.pose
        p = self.odom.position
        self.trail.add(p.x, p.y, p.z)

    def on_path(self, msg):
        self.path = [(q.pose.position.x, q.pose.position.y, q.pose.position.z)
                     for q in msg.poses]

    def on_gate(self, msg):
        self.gate = msg

    def on_layers(self, msg):
        self.layers = msg
        self.layers_received = self.now()

    def on_detections(self, msg):
        best = best_detection_per_class(msg.detections, self.min_confidence, CLASS_TO_PART)
        for class_name, det in best.items():
            name = CLASS_TO_PART[class_name]
            self.parts[name].seen(self.now())
            corners = bbox_corners_px(det)
            if self.K is not None and is_inside_image(corners, *self.img_size, 3.0):
                self.waiting.append((self.now(), msg.header, name, det))
        self.waiting = self.waiting[-100:]

    def place_waiting(self):
        still = []
        for received, header, name, det in self.waiting:
            stamp = Time.from_msg(header.stamp)
            try:
                tf = self.tf_buffer.lookup_transform(self.frame, header.frame_id, stamp).transform
            except TransformException as e:
                if self.now() - received < 1.0:
                    still.append((received, header, name, det))
                else:
                    self.get_logger().warn(f'TF yok, parça haritaya konamadı: {e}',
                                           throttle_duration_sec=5.0)
                continue
            q, t = tf.rotation, tf.translation
            xyz = rough_part_position(
                det.bbox_center_x, det.bbox_center_y, det.bbox_height, PARTS[name]['height'],
                self.K, self.dist, Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                np.array([t.x, t.y, t.z]))
            if xyz is not None:
                self.parts[name].add_position(xyz)
        self.waiting = still

    def marker(self, ns, kind, color, alpha=1.0, scale=(0.1, 0.1, 0.1), xyz=(0.0, 0.0, 0.0)):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns = ns
        m.id = len(self.out.markers)
        m.type = kind
        m.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(s) for s in scale)
        m.color.r, m.color.g, m.color.b = color
        m.color.a = alpha
        self.out.markers.append(m)
        return m

    def text(self, ns, xyz, text, color=WHITE, size=0.14):
        m = self.marker(ns, Marker.TEXT_VIEW_FACING, color, scale=(0.0, 0.0, size), xyz=xyz)
        m.text = text

    def line(self, ns, points, color, alpha=1.0, width=0.02):
        m = self.marker(ns, Marker.LINE_STRIP, color, alpha, (width, 0.0, 0.0))
        m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in points]

    def sight_line(self, xyz):
        if self.odom is not None:
            p = self.odom.position
            self.line('su_an_goruyor', [(p.x, p.y, p.z), xyz], GREEN, 0.5, 0.01)

    def draw_vehicle(self):
        if self.odom is None:
            return
        p = self.odom.position
        self.marker('arac', Marker.CUBE, CYAN, 0.6, (0.5, 0.35, 0.25),
                    (p.x, p.y, p.z)).pose.orientation = self.odom.orientation
        self.marker('arac', Marker.ARROW, CYAN, 1.0, (0.7, 0.05, 0.05),
                    (p.x, p.y, p.z)).pose.orientation = self.odom.orientation
        self.text('arac', (p.x, p.y, p.z + 0.35), f'z {p.z:.2f}', CYAN)
        if len(self.trail.points) > 1:
            self.line('arac_izi', self.trail.points, CYAN, 0.7)

    def draw_path(self):
        if len(self.path) < 2:
            return
        self.line('rota', self.path, YELLOW, 0.9, 0.04)
        for i, xyz in enumerate(self.path[1:], start=1):
            last = i == len(self.path) - 1
            size = 0.2 if last else 0.1
            self.marker('rota', Marker.SPHERE, YELLOW, 1.0, (size, size, size), xyz)
            self.text('rota_yazi', (xyz[0], xyz[1], xyz[2] - 0.2),
                      f'{i} hedef' if last else str(i), YELLOW, 0.12)

    def draw_gate(self, now):
        if self.gate is not None:
            pose = self.gate.pose.pose
            c = self.gate.pose.covariance
            center = (pose.position.x, pose.position.y, pose.position.z)
            yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        for name, sight in self.parts.items():
            part = PARTS[name]
            rough = sight.position
            where = rough
            if self.gate is not None:
                where = part_position(center, yaw, part['offset_x'], part['offset_y'])
                m = self.marker('kapi', Marker.CUBE, GREEN if sight.hits else GREY,
                                0.9 if sight.hits else 0.3,
                                (0.05, part['width'], part['height']), where)
                m.pose.orientation = pose.orientation
            if rough is not None:
                self.marker('kapi_kaba', Marker.SPHERE, ORANGE, 0.8, (0.12, 0.12, 0.12), rough)
            if where is None:
                continue
            count = f'{sight.hits} kez' if sight.hits else 'gorulmedi'
            self.text('kapi_yazi', (where[0], where[1], where[2] + part['height'] / 2 + 0.12),
                      f'{LABELS[name]}\n{count}')
            if sight.visible(now, self.hold):
                self.sight_line(where)
        if self.gate is not None:
            sigma = math.sqrt(max(c[0] + c[7], 0.0))
            self.text('kapi_yazi', (center[0], center[1], center[2] + 1.3),
                      f'KAPI  +-{sigma:.2f} m', GREEN, 0.2)

    def draw_slalom(self, now):
        if self.layers is None:
            return
        stamp = seconds(self.layers.header.stamp)
        since = now - self.layers_received
        for pipe in self.layers.pipes:
            top, bottom = (pipe.z_top, pipe.z_bottom) if pipe.height_known else PIPE_Z
            x, y = pipe.position.x, pipe.position.y
            visible = stamp - seconds(pipe.last_seen) + since < self.hold
            self.marker('boru', Marker.CYLINDER, RED if pipe.color == 'red' else WHITE,
                        1.0 if visible else 0.55, (0.08, 0.08, max(top - bottom, 0.1)),
                        (x, y, 0.5 * (top + bottom)))
            self.text('boru_yazi', (x, y, top + 0.12),
                      f'{pipe.hits} kez +-{pipe.sigma_xy:.2f} m', size=0.11)
            if visible:
                self.sight_line((x, y, 0.5 * (top + bottom)))
        for layer in self.layers.layers:
            row = [layer.red]
            if layer.has_left:
                row.insert(0, layer.white_left)
            if layer.has_right:
                row.append(layer.white_right)
            z = layer.center_z if layer.depth_known else 0.5 * sum(PIPE_Z)
            if len(row) > 1:
                self.line('katman', [(q.position.x, q.position.y, z) for q in row], GREEN)
            sides = (('sol', layer.has_left), ('sag', layer.has_right))
            missing = [side for side, ok in sides if not ok]
            note = f'\n{" ve ".join(missing)} beyaz yok' if missing else ''
            red = layer.red
            self.text('katman', (red.position.x, red.position.y, z + 0.9),
                      f'KATMAN {layer.index + 1}{note}', GREEN, 0.2)

    def publish(self):
        self.place_waiting()
        self.out = MarkerArray()
        self.marker('', Marker.CUBE, WHITE).action = Marker.DELETEALL
        now = self.now()
        self.draw_vehicle()
        self.draw_path()
        self.draw_gate(now)
        self.draw_slalom(now)
        self.pub.publish(self.out)


def main(args=None):
    rclpy.init(args=args)
    node = MissionMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
