#!/usr/bin/env python3
import gc
import os
import traceback

import numpy as np
import rclpy
import torch
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from ultralytics import YOLO

from auv_interfaces.msg import DetectionArray
from utils.debug_helper import draw_debug, build_compressed_msg
from utils.yolo_helper import get_detections

NO_TASK = 'none'
YOLO_TASKS = {'bbox': 'detect', 'obb': 'obb', 'keypoint': 'pose'}

LATEST_ONLY_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
DETECTION_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                           reliability=ReliabilityPolicy.RELIABLE)


class UniversalYoloLifecycleNode(LifecycleNode):
    def __init__(self):
        super().__init__('universal_yolo_node')

        self.declare_parameter('models_dir', '')  # '' -> share/auv_vision/models
        self.declare_parameter('image_topic', '/camera/camera/color/image_raw')
        self.declare_parameter('detections_topic', '/yolo/detections')
        self.declare_parameter('debug_image_topic', '/yolo/debug_image')
        self.declare_parameter('debug_compressed', True)
        self.declare_parameter('debug_jpeg_quality', 50)

        self.declare_parameter('task', NO_TASK)
        self.declare_parameter('model', '')
        self.declare_parameter('model_type', 'bbox')
        self.declare_parameter('conf', 0.5)

        self.bridge = CvBridge()
        self.model = None
        self.loaded = None
        self.conf = self.get_parameter('conf').value
        self.configured = False
        self.image_sub = None
        self.det_pub = None
        self.debug_pub = None

        # Tüm declare_parameter'lardan sonra kaydedilmeli.
        self.add_on_set_parameters_callback(self._on_set_parameters)

    # ---------------------------------------------------------------- görev / model

    def _on_set_parameters(self, params):
        new = {p.name: p.value for p in params}
        if 'conf' in new and not 0.0 < new['conf'] <= 1.0:
            return SetParametersResult(successful=False, reason=f"conf={new['conf']} (0, 1] olmalı")

        if 'task' in new and self.configured:
            def value(name):
                return new[name] if name in new else self.get_parameter(name).value
            try:
                self._switch(new['task'], value('model'), value('model_type'), value('conf'))
            except Exception as e:
                self.get_logger().error(f'Görev geçişi başarısız: {e}\n{traceback.format_exc()}')
                current = self.loaded[0] if self.loaded else NO_TASK
                return SetParametersResult(
                    successful=False, reason=f"{e} (node şu an '{current}' görevinde)")

        if 'conf' in new:
            self.conf = new['conf']
        return SetParametersResult(successful=True)

    def _model_path(self, model):
        if os.path.isabs(model):
            return model
        models_dir = (self.get_parameter('models_dir').value
                      or os.path.join(get_package_share_directory('auv_vision'), 'models'))
        return os.path.join(models_dir, model)

    def _switch(self, task, model, model_type, conf):
        if task == NO_TASK:
            self._unload_model()
            return

        path = self._model_path(model)
        if self.loaded == (task, path, model_type):
            return
        if model_type not in YOLO_TASKS:
            raise ValueError(f"model_type '{model_type}' geçersiz, {list(YOLO_TASKS)} olmalı")
        if not os.path.isfile(path):
            raise FileNotFoundError(f'Model dosyası yok: {path}')

        self._unload_model()
        self.get_logger().info(f"'{task}' yükleniyor: {path} ({model_type})")
        new_model = YOLO(path, task=YOLO_TASKS[model_type])
        if new_model.task != YOLO_TASKS[model_type]:
            raise ValueError(f"model_type '{model_type}' verildi ama model '{new_model.task}' tipinde")
        new_model.predict(np.zeros((480, 640, 3), np.uint8), verbose=False, conf=conf)

        self.model = new_model
        self.loaded = (task, path, model_type)
        self.get_logger().info(f"'{task}' hazır. Sınıflar: {list(new_model.names.values())}")

    def _unload_model(self):
        self.model = None 
        self.loaded = None
        gc.collect()
        if torch.cuda.is_available():
            torch.cuda.empty_cache()

    # ---------------------------------------------------------------- lifecycle

    def _release(self):
        self.configured = False
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        for pub in (self.det_pub, self.debug_pub):
            if pub is not None:
                self.destroy_lifecycle_publisher(pub)
        self.det_pub = self.debug_pub = None
        self._unload_model()

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self.det_pub = self.create_lifecycle_publisher(
                DetectionArray, self.get_parameter('detections_topic').value, DETECTION_QOS)
            topic = self.get_parameter('debug_image_topic').value
            if self.get_parameter('debug_compressed').value:
                self.debug_pub = self.create_lifecycle_publisher(
                    CompressedImage, topic + '/compressed', LATEST_ONLY_QOS)
            else:
                self.debug_pub = self.create_lifecycle_publisher(Image, topic, LATEST_ONLY_QOS)

            p = {n: self.get_parameter(n).value for n in ('task', 'model', 'model_type', 'conf')}
            self._switch(p['task'], p['model'], p['model_type'], p['conf'])
        except Exception as e:
            self.get_logger().error(f'Configure başarısız: {e}\n{traceback.format_exc()}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self.configured = True
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.image_sub = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.image_callback, LATEST_ONLY_QOS)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return TransitionCallbackReturn.SUCCESS

    # ---------------------------------------------------------------- inference

    def image_callback(self, msg: Image):
        if self.model is None:
            return  # görev 'none'
        task, _, model_type = self.loaded
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            results = self.model.predict(frame, verbose=False, conf=self.conf)

            det_msg = get_detections(results[0], msg.header, self.model.names, model_type)
            det_msg.task = task
            self.det_pub.publish(det_msg)

            if self.debug_pub.get_subscription_count() > 0:
                debug = draw_debug(frame, results, det_msg, model_type)
                if self.debug_pub.msg_type is CompressedImage:
                    out = build_compressed_msg(
                        debug, msg.header, self.get_parameter('debug_jpeg_quality').value)
                else:
                    out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
                    out.header = msg.header
                if out is not None:
                    self.debug_pub.publish(out)
        except Exception as e:
            self.get_logger().error(f'image_callback hatası: {e}\n{traceback.format_exc()}')


def main(args=None):
    rclpy.init(args=args)
    node = UniversalYoloLifecycleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
