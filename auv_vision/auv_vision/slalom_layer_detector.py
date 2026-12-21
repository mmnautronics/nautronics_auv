#!/usr/bin/env python3
import math

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener

from auv_interfaces.msg import DetectionArray, SlalomLayer, SlalomLayers, SlalomPipe
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray

from utils.slalom_layers import SlalomLayerer
from utils.slalom_perception import (
    candidates_from_detections, depth_to_meters, depth_view, draw_debug, measure_pipe,
    observation_to_odom, RED, WHITE,
)
from utils.slalom_tracker import PipeMeasurement, PipeTracker

SENSOR_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                        reliability=ReliabilityPolicy.BEST_EFFORT)
DETECTION_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                           reliability=ReliabilityPolicy.RELIABLE)

PARAMS = {
    'detections_topic': '/slalom/detections',
    'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
    'camera_info_topic': '/camera/camera/color/camera_info',
    'layers_topic': '/slalom/layers',
    'markers_topic': '/slalom/markers',
    'debug_image_topic': '/slalom/debug_image',
    'odom_frame': 'odom',
    'base_frame': 'base_link',
    'use_depth': True,
    'red_class': 'red_pipe',
    'white_class': 'white_pipe',
    'min_conf': 0.4,
    'min_box_height_px': 10,
    'depth_band_frac': 0.34,
    'sync_queue': 15,
    'sync_slop_s': 0.05,
    'tf_timeout_s': 0.05,
    'tf_max_lag_s': 0.1,
    'depth_scale': 0.001,
    'pipe_length': 0.9,
    'length_ratio_min': 0.5,
    'length_ratio_max': 1.5,
    'min_range': 0.3,
    'max_range': 8.0,
    'edge_margin_px': 3,
    'size_rel_sigma': 0.05,
    'depth_sigma0': 0.02,
    'depth_sigma2': 0.01,
    'fusion_rel_tol': 0.35,
    'min_z': -50.0,
    'max_z': 0.2,
    'track_q': 1e-4,
    'track_gate_chi2': 9.21,
    'track_assoc_radius': 0.6,
    'track_min_hits': 5,
    'track_tentative_timeout_s': 3.0,
    'track_merge_radius': 0.25,
    'track_max_sigma': 0.6,
    'layer_along_tol': 0.7,
    'layer_min_white_offset': 0.4,
    'layer_max_white_offset': 2.5,
    'layer_max_gap': 4.0,
    'course_alpha': 0.2,
    'course_yaw_deg': float('nan'),
    'course_hint_deg': float('nan'),
    'publish_debug': True,
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlalomLayerDetector(LifecycleNode):

    def __init__(self):
        super().__init__('slalom_layer_detector')
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)
        self.bridge = CvBridge()
        self.p = None
        self.K = None
        self.img_size = None
        self.active = False
        self.subs = []
        self.mf_subs = []
        self.sync = None
        self.pubs = []
        self.tf_buffer = None
        self.tf_listener = None
        self.tracker = None
        self.layerer = None

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.p = {name: self.get_parameter(name).value for name in PARAMS}
        p = self.p
        p['length_ratio'] = (p['length_ratio_min'], p['length_ratio_max'])
        self.class_map = {p['red_class']: RED, p['white_class']: WHITE}
        self.tracker = PipeTracker(p['track_q'], p['track_gate_chi2'], p['track_assoc_radius'],
                                   p['track_min_hits'], p['track_tentative_timeout_s'],
                                   p['track_merge_radius'], p['track_max_sigma'])
        fixed = p['course_yaw_deg']
        self.layerer = SlalomLayerer(p['layer_along_tol'], p['layer_min_white_offset'],
                                     p['layer_max_white_offset'], p['course_alpha'],
                                     None if math.isnan(fixed) else math.radians(fixed),
                                     p['layer_max_gap'])
        self.tf_timeout = Duration(seconds=p['tf_timeout_s'])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        self.layers_pub = self.create_lifecycle_publisher(SlalomLayers, p['layers_topic'], 10)
        self.markers_pub = self.create_lifecycle_publisher(MarkerArray, p['markers_topic'], 10)
        self.debug_pub = self.create_lifecycle_publisher(Image, p['debug_image_topic'], 2)
        self.pubs = [self.layers_pub, self.markers_pub, self.debug_pub]

        self.subs.append(self.create_subscription(
            CameraInfo, p['camera_info_topic'], self.on_camera_info, SENSOR_QOS))
        det_sub = message_filters.Subscriber(self, DetectionArray, p['detections_topic'],
                                             qos_profile=DETECTION_QOS)
        if p['use_depth']:
            depth_sub = message_filters.Subscriber(self, Image, p['depth_topic'],
                                                   qos_profile=SENSOR_QOS)
            self.sync = message_filters.ApproximateTimeSynchronizer(
                [det_sub, depth_sub], p['sync_queue'], p['sync_slop_s'])
            self.sync.registerCallback(self.on_frame)
            self.mf_subs = [det_sub, depth_sub]
        else:
            det_sub.registerCallback(lambda msg: self.on_frame(msg, None))
            self.mf_subs = [det_sub]
        self.get_logger().info(
            f'Yapılandırıldı: YOLO {p["detections_topic"]}, '
            f'derinlik {p["depth_topic"] if p["use_depth"] else "kapalı"}')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.tracker.reset()
        self.layerer.reset()
        hint = self.get_parameter('course_hint_deg').value
        if hint is not None and not math.isnan(hint):
            self.layerer.seed(math.radians(hint))
            self.get_logger().info(f'Aktif, boru haritası sıfırlandı, rota ipucu {hint:.1f}°')
        else:
            self.get_logger().info('Aktif, boru haritası sıfırlandı, rota ipucu yok')
        self.active = True
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.active = False
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._destroy()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._destroy()
        return TransitionCallbackReturn.SUCCESS

    def _destroy(self):
        self.active = False
        for sub in self.subs:
            self.destroy_subscription(sub)
        for sub in self.mf_subs:
            self.destroy_subscription(sub.sub)
        for pub in self.pubs:
            self.destroy_lifecycle_publisher(pub)
        self.subs, self.mf_subs, self.pubs = [], [], []
        self.sync = None
        self.tf_listener = None
        self.tf_buffer = None
        self.K = None

    def on_camera_info(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.img_size = (msg.width, msg.height)

    def lookup(self, target, source, stamp):
        try:
            tf = self.tf_buffer.lookup_transform(target, source, stamp, timeout=self.tf_timeout)
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
            except TransformException as e:
                self.get_logger().warn(f'TF yok ({source} -> {target}): {e}',
                                       throttle_duration_sec=2.0)
                return None
            lag = (stamp - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            if abs(lag) > self.p['tf_max_lag_s']:
                self.get_logger().warn(f'TF {lag:.2f} s eski ({source} -> {target})',
                                       throttle_duration_sec=2.0)
                return None
        q, t = tf.transform.rotation, tf.transform.translation
        return (Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                np.array([t.x, t.y, t.z]), yaw_of(q))

    def on_frame(self, det_msg, depth_msg):
        if not self.active:
            return
        if self.K is None:
            self.get_logger().warn('camera_info bekleniyor', throttle_duration_sec=2.0)
            return
        p = self.p
        img_size = self.img_size
        depth = None
        if depth_msg is not None:
            depth = depth_to_meters(self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough'),
                                    p['depth_scale'])
        stamp = Time.from_msg(det_msg.header.stamp)
        cands = candidates_from_detections(det_msg.detections, self.class_map, p['min_conf'],
                                           p['min_box_height_px'], *img_size,
                                           p['depth_band_frac'])

        cam = self.lookup(p['odom_frame'], det_msg.header.frame_id, stamp)
        if cam is None:
            return
        R_oc, t_oc, _ = cam

        observations, rejected, meas = [], [], []
        t = stamp.nanoseconds * 1e-9
        for cand in cands:
            obs = measure_pipe(cand, depth, self.K, img_size, p)
            if obs is None:
                rejected.append(cand)
                continue
            center, z_top, z_bottom, cov = observation_to_odom(obs, R_oc, t_oc, self.K)
            if not (p['min_z'] <= center[2] <= p['max_z']):
                rejected.append(cand)
                continue
            observations.append(obs)
            meas.append(PipeMeasurement(obs.color, center[:2].copy(), cov, z_top, z_bottom,
                                        obs.height_known, t))
        self.tracker.update(meas, t)

        pipes = self.tracker.confirmed()
        if self.layerer.course_yaw is None and any(x.color == RED for x in pipes):
            base = self.lookup(p['odom_frame'], p['base_frame'], stamp)
            if base is not None:
                self.layerer.seed(base[2])
                self.get_logger().info(
                    f'Slalom görüldü, ilk rota yönü {math.degrees(base[2]):.1f}°')
        layers = self.layerer.update(pipes)
        self.publish(det_msg.header.stamp, pipes, layers)
        if p['publish_debug'] and self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(det_msg.header, depth, observations, rejected)

    def publish_debug(self, header, depth, observations, rejected):
        w, h = self.img_size
        if depth is None:
            base = np.zeros((h, w, 3), np.uint8)
        else:
            base = cv2.resize(depth_view(depth, self.p['max_range']), (w, h),
                              interpolation=cv2.INTER_NEAREST)
        dbg = self.bridge.cv2_to_imgmsg(draw_debug(base, observations, rejected), 'bgr8')
        dbg.header = header
        self.debug_pub.publish(dbg)

    def pipe_msg(self, t):
        m = SlalomPipe()
        m.id = int(t.id)
        m.color = t.color
        m.position = Point(x=float(t.x[0]), y=float(t.x[1]),
                           z=float(t.z_mid) if t.z_mid is not None else 0.0)
        m.height_known = t.z_top is not None
        m.z_top = float(t.z_top) if t.z_top is not None else 0.0
        m.z_bottom = float(t.z_bottom) if t.z_bottom is not None else 0.0
        m.sigma_xy = float(t.sigma_xy)
        m.hits = int(t.hits)
        m.last_seen = Time(nanoseconds=int(t.last_seen * 1e9)).to_msg()
        return m

    def publish(self, stamp, pipes, layers):
        msg = SlalomLayers()
        msg.header.stamp = stamp
        msg.header.frame_id = self.p['odom_frame']
        msg.course_known = self.layerer.course_yaw is not None
        msg.course_yaw = float(self.layerer.course_yaw or 0.0)
        msg.pipes = [self.pipe_msg(t) for t in pipes]
        for i, layer in enumerate(layers):
            lm = SlalomLayer()
            lm.index = i
            lm.red = self.pipe_msg(layer.red)
            lm.has_left = layer.left is not None
            if lm.has_left:
                lm.white_left = self.pipe_msg(layer.left)
            lm.has_right = layer.right is not None
            if lm.has_right:
                lm.white_right = self.pipe_msg(layer.right)
            lm.normal_yaw = float(layer.normal_yaw)
            cz = layer.center_z
            lm.depth_known = cz is not None
            lm.center_z = float(cz) if cz is not None else 0.0
            msg.layers.append(lm)
        self.layers_pub.publish(msg)
        if self.markers_pub.get_subscription_count() > 0:
            self.markers_pub.publish(self.markers(msg))

    def markers(self, msg):
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        for i, pipe in enumerate(msg.pipes):
            m = Marker()
            m.header = msg.header
            m.ns = 'pipes'
            m.id = i
            m.type = Marker.CYLINDER
            m.pose.position.x = pipe.position.x
            m.pose.position.y = pipe.position.y
            top = pipe.z_top if pipe.height_known else -0.5
            bottom = pipe.z_bottom if pipe.height_known else -1.4
            m.pose.position.z = 0.5 * (top + bottom)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.08
            m.scale.z = max(top - bottom, 0.1)
            m.color.a = 1.0
            m.color.r = 1.0
            m.color.g = m.color.b = 0.0 if pipe.color == RED else 1.0
            out.markers.append(m)
        for layer in msg.layers:
            m = Marker()
            m.header = msg.header
            m.ns = 'layers'
            m.id = layer.index
            m.type = Marker.ARROW
            m.pose.position = layer.red.position
            m.pose.orientation.z = math.sin(layer.normal_yaw / 2.0)
            m.pose.orientation.w = math.cos(layer.normal_yaw / 2.0)
            m.scale.x, m.scale.y, m.scale.z = 0.8, 0.06, 0.06
            m.color.a, m.color.g = 1.0, 1.0
            out.markers.append(m)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = SlalomLayerDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
