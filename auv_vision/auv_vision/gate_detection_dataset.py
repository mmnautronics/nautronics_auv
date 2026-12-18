#!/usr/bin/env python3
"""
Kapı tespit veri seti: aracı rastgele pozlara ışınlar, tespitleri ve kapının gerçek pozunu yazar.

Her poz için:
  1. araç Gazebo set_pose ile kapının önüne ya da arkasına ışınlanır,
  2. araç pozda tutulur (hold_period_s aralıkla tekrar ışınlanır; araç pozitif yüzer),
     settle_s kadar (sim zamanı) beklenir, eski kareler atılır,
  3. sonraki frames_per_pose kare için modelin TÜM tespitleri ve o karedeki ground truth yazılır.

CSV: her satır bir tespit. Tespit olmayan karelerde de bir satır yazılır (n_det=0, tespit
sütunları boş), böylece kaçırılan durumlar da veri setinde kalır.

Kullanım (sim + YOLO aktifken):
  ros2 run auv_vision gate_detection_dataset --ros-args -p use_sim_time:=true -p samples:=200
"""
import csv
import json
import math
import os
import subprocess
import threading
import time
from collections import deque
from datetime import datetime

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from auv_interfaces.msg import DetectionArray
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo

from .gate_detect_config import GATE_PARTS_REGISTRY

# Kapı mesh'i: X geçiş yönü, Y sol, Z yukarı. Kapı çerçevesi: X sağ, Y aşağı, Z geçiş yönü.
R_MODEL_GATE = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])

# (sütun, açıklama, format)
COLUMNS = [
    ('sample', 'Işınlama pozu numarası (0..samples-1)', 'd'),
    ('frame', 'Pozdaki kare numarası (0..frames_per_pose-1)', 'd'),
    ('stamp_s', 'Karenin zaman damgası, sim zamanı (s)', '.3f'),
    ('side', 'Araç kapının hangi tarafında: front (geliş yönü) / back', 's'),
    ('veh_x_m', 'Araç (base_link) dünya konumu x (m)', '.3f'),
    ('veh_y_m', 'Araç dünya konumu y (m)', '.3f'),
    ('veh_z_m', 'Araç dünya konumu z (m)', '.3f'),
    ('veh_yaw_deg', 'Araç dünya yaw (derece)', '.2f'),
    ('gate_x_m', 'Kapı merkezi, kamera optical çerçevesinde x (sağ, m)', '.4f'),
    ('gate_y_m', 'Kapı merkezi, kamerada y (aşağı, m)', '.4f'),
    ('gate_z_m', 'Kapı merkezi, kamerada z (ileri, m)', '.4f'),
    ('gate_dist_m', 'Kamera ile kapı merkezi arası gerçek mesafe (m)', '.4f'),
    ('gate_bearing_deg', 'Kapı merkezinin görüş eksenine göre yatay açısı (+ sağ)', '.2f'),
    ('gate_yaw_deg', 'Kapı normalinin kameraya göre yaw\'ı (0: tam karşıdan, arkadan ~±180)',
     '.2f'),
    ('gate_rx', 'Gerçek R_cam_gate, rotation vector x (rad)', '.5f'),
    ('gate_ry', 'Gerçek R_cam_gate, rotation vector y (rad)', '.5f'),
    ('gate_rz', 'Gerçek R_cam_gate, rotation vector z (rad)', '.5f'),
    ('n_det', 'Bu karedeki toplam tespit sayısı', 'd'),
    ('det', 'Karedeki tespit sırası (boş: tespit yok)', 'd'),
    ('class_id', 'Model sınıf numarası', 'd'),
    ('part', 'Sınıfın parça adı (gate_detect_config)', 's'),
    ('conf', 'Tespit güveni', '.3f'),
    ('bbox_cx_px', 'Bbox merkezi x (piksel)', '.1f'),
    ('bbox_cy_px', 'Bbox merkezi y (piksel)', '.1f'),
    ('bbox_w_px', 'Bbox genişliği (piksel)', '.1f'),
    ('bbox_h_px', 'Bbox yüksekliği (piksel)', '.1f'),
]


def pose_to_matrix(position, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = position
    return T


class GateDetectionDataset(Node):

    def __init__(self):
        super().__init__('gate_detection_dataset')

        params = {
            'world': 'robosub_2026',
            'model': 'prototype_vehicle',
            'detections_topic': '/yolo/detections',
            'camera_info_topic': '/camera/front/camera_info',
            'gt_odom_topic': '/odom',
            'base_frame': 'base_link',
            'gate_world_pose': [-5.0, 3.25, -1.67, 0.2],   # robosub_2026.world [x, y, z, yaw]
            'gate_center_offset': [0.0, 0.0, 0.762],       # mesh orijini -> kapı merkezi
            'samples': 200,
            'frames_per_pose': 3,
            'settle_s': 0.6,
            'pose_timeout_s': 5.0,
            'back_ratio': 0.35,          # pozların ne kadarı kapının arkasında
            'min_dist': 1.5,
            'max_dist': 10.0,
            'max_view_angle_deg': 60.0,
            'depth_jitter_m': 0.6,
            'heading_jitter_deg': 18.0,
            'min_z': -2.0,
            'max_z': -0.3,
            'max_gt_dt_s': 0.05,
            'hold_period_s': 0.2,       # kayıt boyunca aracı pozda tutmak için tekrar ışınla
            'max_pose_drift_m': 0.5,     # GT araç konumu ışınlanan konumdan bu kadar uzaksa atla
            'seed': 1,
            'output_dir': os.path.expanduser('~/gate_pnp_logs'),
        }
        for name, default in params.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in params}

        gx, gy, gz, gyaw = self.p['gate_world_pose']
        self.R_world_model = Rotation.from_euler('z', gyaw).as_matrix()
        self.gate_center = (np.array([gx, gy, gz])
                            + self.R_world_model @ np.array(self.p['gate_center_offset']))
        self.T_world_gate = np.eye(4)
        self.T_world_gate[:3, :3] = self.R_world_model @ R_MODEL_GATE
        self.T_world_gate[:3, 3] = self.gate_center
        self.rng = np.random.default_rng(self.p['seed'])

        self.camera_info = None
        self.T_base_cam = None
        self.gt_buffer = deque(maxlen=500)
        self.collecting_after = None      # bu zamandan sonraki kareler toplanır
        self.frames = []
        self.hold_target = None           # (pos, yaw): arka plan thread'i aracı burada tutar
        self._hold_stop = threading.Event()
        self._hold_thread = threading.Thread(target=self._hold_loop, daemon=True)
        self._hold_thread.start()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, self.p['camera_info_topic'],
                                 self.camera_info_callback, 10)
        self.create_subscription(Odometry, self.p['gt_odom_topic'], self.gt_callback, 50)
        self.create_subscription(DetectionArray, self.p['detections_topic'],
                                 self.detection_callback, 10)

    # ------------------------------------------------------------------ callbacks

    def camera_info_callback(self, msg):
        self.camera_info = msg

    def gt_callback(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.gt_buffer.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
                               pose_to_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])))

    def detection_callback(self, msg):
        if self.collecting_after is None:
            return
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if stamp > self.collecting_after:
            self.frames.append((stamp, msg))

    # ------------------------------------------------------------------ yardımcılar

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, timeout_s):
        """Koşul sağlanana kadar ya da sim zamanında timeout_s geçene kadar spin.

        /clock henüz gelmediyse (sim zamanı 0) süre saymaya başlanmaz; sim duraklatılmışsa
        takılmamak için ayrıca duvar saatiyle bir üst sınır var.
        """
        start = None
        wall_deadline = time.monotonic() + 5.0 * timeout_s + 10.0
        while rclpy.ok() and not condition():
            rclpy.spin_once(self, timeout_sec=0.05)
            now = self.sim_now()
            if start is None and now > 0.0:
                start = now
            if (start is not None and now - start > timeout_s) or time.monotonic() > wall_deadline:
                return False
        return bool(condition())

    def wait_for_inputs(self):
        ok = self.spin_until(lambda: (self.camera_info is not None and len(self.gt_buffer) > 0
                                      and self.sim_now() > 0.0), 10.0)
        if not ok:
            raise RuntimeError('camera_info ya da /odom gelmiyor (sim ve use_sim_time açık mı?)')
        while rclpy.ok() and self.T_base_cam is None:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.p['base_frame'], self.camera_info.header.frame_id, Time())
                t, q = tf.transform.translation, tf.transform.rotation
                self.T_base_cam = pose_to_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.1)

    def sample_pose(self):
        p = self.p
        side = 'back' if self.rng.random() < p['back_ratio'] else 'front'
        dist = self.rng.uniform(p['min_dist'], p['max_dist'])
        view = math.radians(self.rng.uniform(-p['max_view_angle_deg'], p['max_view_angle_deg']))
        sign = -1.0 if side == 'front' else 1.0       # ön: model -X, arka: model +X
        offset = np.array([sign * dist * math.cos(view), dist * math.sin(view), 0.0])
        pos = self.gate_center + self.R_world_model @ offset
        pos[2] = float(np.clip(self.gate_center[2] + self.rng.uniform(-1, 1) * p['depth_jitter_m'],
                               p['min_z'], p['max_z']))
        to_gate = self.gate_center - pos
        yaw = math.atan2(to_gate[1], to_gate[0])
        yaw += math.radians(self.rng.uniform(-p['heading_jitter_deg'], p['heading_jitter_deg']))
        return side, pos, yaw

    def set_pose(self, pos, yaw):
        q = Rotation.from_euler('z', yaw).as_quat()
        req = (f'name: "{self.p["model"]}" '
               f'position {{x: {pos[0]:.4f} y: {pos[1]:.4f} z: {pos[2]:.4f}}} '
               f'orientation {{x: {q[0]:.6f} y: {q[1]:.6f} z: {q[2]:.6f} w: {q[3]:.6f}}}')
        try:
            out = subprocess.run(
                ['gz', 'service', '-s', f"/world/{self.p['world']}/set_pose",
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '2000', '--req', req],
                capture_output=True, text=True, timeout=5.0)
        except subprocess.TimeoutExpired:
            return False
        return 'data: true' in out.stdout

    def _hold_loop(self):
        """Kontrolcü yokken araç yüzeye çıkar; hold_target'a periyodik tekrar ışınla."""
        while not self._hold_stop.is_set():
            target = self.hold_target
            if target is not None and self.p['hold_period_s'] > 0.0:
                self.set_pose(*target)
            self._hold_stop.wait(max(self.p['hold_period_s'], 0.05))

    def current_pose(self):
        try:
            out = subprocess.run(['gz', 'model', '-m', self.p['model'], '-p'],
                                 capture_output=True, text=True, timeout=10.0).stdout
            nums = [ln.strip().strip('[]').split() for ln in out.splitlines()
                    if ln.strip().startswith('[')]
            return np.array(nums[-2], dtype=float), float(nums[-1][2])
        except (subprocess.TimeoutExpired, IndexError, ValueError):
            return None

    def ground_truth(self, stamp, commanded_pos):
        # /odom karenin gerisindeyse yetişmesini bekle
        self.spin_until(lambda: self.gt_buffer[-1][0] >= stamp, 1.0)
        gt_stamp, T_world_base = min(self.gt_buffer, key=lambda g: abs(g[0] - stamp))
        if abs(gt_stamp - stamp) > self.p['max_gt_dt_s']:
            self.get_logger().warn(f'Ground truth zaman farkı {gt_stamp - stamp:+.3f} s, '
                                   'kare atlandı')
            return None
        drift = float(np.linalg.norm(T_world_base[:3, 3] - commanded_pos))
        if drift > self.p['max_pose_drift_m']:
            self.get_logger().warn(f'Araç ışınlanan konumdan {drift:.2f} m uzakta, kare atlandı')
            return None
        T_cam_gate = np.linalg.inv(T_world_base @ self.T_base_cam) @ self.T_world_gate
        return T_world_base, T_cam_gate

    # ------------------------------------------------------------------ çıktı

    def frame_rows(self, sample, frame, stamp, side, msg, gt):
        T_world_base, T_cam_gate = gt
        c, R = T_cam_gate[:3, 3], T_cam_gate[:3, :3]
        rvec = Rotation.from_matrix(R).as_rotvec()
        base = {
            'sample': sample, 'frame': frame, 'stamp_s': stamp, 'side': side,
            'veh_x_m': T_world_base[0, 3], 'veh_y_m': T_world_base[1, 3],
            'veh_z_m': T_world_base[2, 3],
            'veh_yaw_deg': math.degrees(math.atan2(T_world_base[1, 0], T_world_base[0, 0])),
            'gate_x_m': c[0], 'gate_y_m': c[1], 'gate_z_m': c[2],
            'gate_dist_m': float(np.linalg.norm(c)),
            'gate_bearing_deg': math.degrees(math.atan2(c[0], c[2])),
            'gate_yaw_deg': math.degrees(math.atan2(R[0, 2], R[2, 2])),
            'gate_rx': rvec[0], 'gate_ry': rvec[1], 'gate_rz': rvec[2],
            'n_det': len(msg.detections),
        }
        if not msg.detections:
            return [base]
        rows = []
        for i, d in enumerate(msg.detections):
            part = GATE_PARTS_REGISTRY.get(d.class_id, {}).get('name', '')
            rows.append({**base, 'det': i, 'class_id': d.class_id, 'part': part,
                         'conf': d.confidence, 'bbox_cx_px': d.bbox_center_x,
                         'bbox_cy_px': d.bbox_center_y, 'bbox_w_px': d.bbox_width,
                         'bbox_h_px': d.bbox_height})
        return rows

    @staticmethod
    def format_row(row):
        out = {}
        for name, _, fmt in COLUMNS:
            v = row.get(name)
            out[name] = '' if v is None else (v if fmt == 's' else format(v, fmt))
        return out

    def write_metadata(self, path, csv_name, stats):
        ci = self.camera_info
        meta = {
            'csv': csv_name,
            'created': datetime.now().isoformat(timespec='seconds'),
            'description': 'Her satır bir YOLO tespiti; kapının gerçek pozu aynı karedeki '
                           'Gazebo ground truth\'undan, kamera optical çerçevesinde.',
            'frames': {
                'camera_optical': 'x sağ, y aşağı, z ileri (' + ci.header.frame_id + ')',
                'gate': 'x sağ, y aşağı, z geçiş yönü; orijin kapı merkezi (bacak ortası)',
                'world': 'Gazebo dünya çerçevesi (araç pozu)',
            },
            'camera': {'K': list(ci.k), 'D': list(ci.d), 'distortion_model': ci.distortion_model,
                       'width': ci.width, 'height': ci.height},
            'gate_world_pose_xyz_yaw': self.p['gate_world_pose'],
            'gate_center_world': self.gate_center.tolist(),
            'T_base_cam': self.T_base_cam.tolist(),
            'class_ids': {str(k): v['name'] for k, v in GATE_PARTS_REGISTRY.items()},
            'gate_parts': list(GATE_PARTS_REGISTRY.values()),
            'parameters': self.p,
            'columns': {name: doc for name, doc, _ in COLUMNS},
            'summary': stats,
        }
        with open(path, 'w') as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)

    # ------------------------------------------------------------------ ana döngü

    def run(self):
        self.wait_for_inputs()
        os.makedirs(self.p['output_dir'], exist_ok=True)
        base = os.path.join(self.p['output_dir'],
                            datetime.now().strftime('gate_detections_%Y%m%d_%H%M%S'))
        csv_path, json_path = base + '.csv', base + '.json'
        start_pose = self.current_pose()
        n = self.p['samples']
        stats = {'poses': 0, 'poses_failed': 0, 'frames': 0, 'frames_without_detection': 0,
                 'frames_skipped_no_gt': 0, 'detections': 0, 'front_poses': 0, 'back_poses': 0}
        self.get_logger().info(f'{n} poz kaydedilecek -> {csv_path}')

        with open(csv_path, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=[c[0] for c in COLUMNS])
            writer.writeheader()
            try:
                for sample in range(n):
                    side, pos, yaw = self.sample_pose()
                    self.hold_target = None
                    if not self.set_pose(pos, yaw):
                        stats['poses_failed'] += 1
                        continue
                    self.hold_target = (pos, yaw)
                    # Işınlanma anı: /odom aracı yeni konumda gösterdiği ilk mesaj

                    def arrived():
                        return np.linalg.norm(self.gt_buffer[-1][1][:3, 3] - pos) < \
                            self.p['max_pose_drift_m']
                    if not self.spin_until(arrived, 3.0):
                        stats['poses_failed'] += 1
                        self.get_logger().warn(f'Poz {sample}: araç yeni konumda görünmedi')
                        continue
                    teleported = self.gt_buffer[-1][0]
                    self.collecting_after = teleported + self.p['settle_s']
                    self.frames = []
                    got = self.spin_until(lambda: len(self.frames) >= self.p['frames_per_pose'],
                                          self.p['settle_s'] + self.p['pose_timeout_s'])
                    self.collecting_after = None
                    if not got:
                        stats['poses_failed'] += 1
                        self.get_logger().warn(f'Poz {sample}: kare gelmedi, atlandı')
                        continue

                    stats['poses'] += 1
                    stats[f'{side}_poses'] += 1
                    for frame, (stamp, msg) in enumerate(self.frames[:self.p['frames_per_pose']]):
                        gt = self.ground_truth(stamp, pos)
                        if gt is None:
                            stats['frames_skipped_no_gt'] += 1
                            continue
                        for row in self.frame_rows(sample, frame, stamp, side, msg, gt):
                            writer.writerow(self.format_row(row))
                        stats['frames'] += 1
                        stats['detections'] += len(msg.detections)
                        stats['frames_without_detection'] += int(not msg.detections)
                    f.flush()
                    if (sample + 1) % 10 == 0:
                        self.get_logger().info(
                            f"{sample + 1}/{n}  kare={stats['frames']}  "
                            f"tespit={stats['detections']}")
            finally:
                self.hold_target = None
                self._hold_stop.set()
                if start_pose is not None:
                    self.set_pose(*start_pose)
                self.write_metadata(json_path, os.path.basename(csv_path), stats)
                print(f'[gate_detection_dataset] {stats}', flush=True)
                print(f'[gate_detection_dataset] CSV: {csv_path}', flush=True)
                print(f'[gate_detection_dataset] JSON: {json_path}', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = GateDetectionDataset()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
