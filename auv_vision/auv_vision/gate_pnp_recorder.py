#!/usr/bin/env python3
"""
Simde kapı PnP doğruluğunu ölçmek için kayıt node'u.

Her /yolo/detections mesajında:
  * ham kapı parçası tespitlerini (bbox) kaydeder, PnP sonradan offline tekrar çalıştırılabilsin,
  * gate_estimation_node ile aynı seçim + solvePnP'yi çalıştırır (aynı helper fonksiyonları),
  * Gazebo ground truth'undan kapının kamera çerçevesindeki gerçek pozunu hesaplar,
  * hataları tek satır olarak CSV'ye yazar.

Karşılaştırma kamera optical çerçevesinde yapılır: EKF hatası işe karışmaz, sadece
YOLO bbox + PnP hatası ölçülür.

Ground truth:
  * Araç: /odom (Gazebo OdometryPublisher, world_gt -> base_link_gt, dünya pozu)
  * Kamera montajı: TF base_link -> <detections header.frame_id> (robot_state_publisher)
  * Kapı: world dosyasındaki sabit poz (gate_world_pose parametresi) + mesh orijininden
    kapı merkezine ofset (gate_center_offset parametresi)

Çıktı: <output_dir>/gate_pnp_<tarih>.csv ve aynı isimde .json (metadata, sütun açıklamaları).

Kullanım:
  ros2 run auv_vision gate_pnp_recorder --ros-args -p use_sim_time:=true
  (Ctrl+C ile bitir; özet log'a basılır)
"""
import csv
import json
import math
import os
from collections import deque
from datetime import datetime

import cv2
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

from utils.estimation_helper import (
    bbox_corners_px,
    best_detection_per_class,
    is_inside_image,
    part_corners_3d,
    solve_gate_pnp,
)

from .gate_detect_config import GATE_PARTS_REGISTRY

PART_NAMES = [part['name'] for part in GATE_PARTS_REGISTRY.values()]
PART_CORNERS_3D = {part['name']: part_corners_3d(part) for part in GATE_PARTS_REGISTRY.values()}
# Model sınıf adı -> parça adı. gate_estimation_node gibi hem "0".."4" hem isim kabul edilir.
CLASS_TO_PART = {}
for _part_id, _part in GATE_PARTS_REGISTRY.items():
    CLASS_TO_PART[str(_part_id)] = _part['name']
    CLASS_TO_PART[_part['name']] = _part['name']

# Kapı modelinin (robosub_gate mesh) eksenleri: X geçiş yönü, Y sol, Z yukarı.
# Bizim kapı çerçevemiz: X sağ, Y aşağı, Z geçiş yönü.
# Sütunlar = kapı eksenlerinin modeldeki karşılığı.
R_MODEL_GATE = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
])

COLUMN_DOC = {
    'stamp_s': 'Tespit mesajının zaman damgası (sim zamanı, s)',
    'n_parts_detected': 'min_confidence üstündeki farklı kapı parçası sayısı',
    'n_parts_used': 'Kenara değmediği için PnP\'ye giren parça sayısı',
    'parts_used': 'PnP\'ye giren parçalar (; ile ayrılmış)',
    '<part>_conf/_cx/_cy/_w/_h': 'Sınıf başına en iyi tespitin ham bbox\'ı (piksel); yoksa boş',
    '<part>_used': '1: PnP\'ye girdi, 0: kenara değdi; tespit yoksa boş',
    'fx, fy, cx, cy, img_w, img_h': 'camera_info intrinsics',
    'gt_dt_s': 'Tespit ile en yakın ground truth mesajı arasındaki zaman farkı (s)',
    'veh_gt_*': 'Aracın (base_link) dünya pozu, Gazebo ground truth',
    'gt_x, gt_y, gt_z': 'Kapı merkezinin kamera optical çerçevesindeki gerçek konumu (m). '
                        'x sağ, y aşağı, z ileri',
    'gt_dist_m': 'Kamera - kapı merkezi gerçek mesafesi (m)',
    'gt_bearing_deg': 'Kapı merkezinin görüş eksenine göre yatay açısı (+ sağ)',
    'gt_yaw_deg': 'Kapının kameraya göre gerçek yaw\'ı (0: tam karşıdan bakış)',
    'gt_rvec_*': 'Gerçek R_cam_gate, rotation vector (rad)',
    'pnp_ok': '1: PnP sonuç verdi, 0: verilemedi (parça yok ya da solvePnP başarısız)',
    'est_*': 'PnP tahmini, gt_* ile aynı tanım',
    'reproj_rmse_px': 'PnP reprojection hatası, RMS (piksel)',
    'err_x, err_y, err_z': 'est - gt, kamera çerçevesinde (m)',
    'err_center_m': 'Merkez hatasının normu (m)',
    'err_yaw_deg': 'est_yaw - gt_yaw, [-180, 180]',
    'err_rot_deg': 'R_est ile R_gt arasındaki toplam açı farkı (derece)',
}


def wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def relative_yaw_deg(R_cam_gate):
    """Kapı geçiş yönünün (kapı Z) kamerada yatay düzlemdeki açısı; 0 = tam karşıdan."""
    pass_dir = R_cam_gate[:, 2]
    return math.degrees(math.atan2(pass_dir[0], pass_dir[2]))


def pose_to_matrix(position, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = position
    return T


class GatePnpRecorder(Node):

    def __init__(self):
        super().__init__('gate_pnp_recorder')

        self.declare_parameter('detections_topic', '/yolo/detections')
        self.declare_parameter('camera_info_topic', '/camera/front/camera_info')
        self.declare_parameter('gt_odom_topic', '/odom')
        self.declare_parameter('base_frame', 'base_link')
        # gate_estimation_node ile aynı olmalı (launch'ta ikisine de 'conf' verilir)
        self.declare_parameter('min_confidence', 0.5)
        self.declare_parameter('edge_margin_px', 3.0)
        # robosub_2026.world: <pose>-5 3.25 -1.67 0 0 0.2</pose>  ->  [x, y, z, yaw]
        self.declare_parameter('gate_world_pose', [-5.0, 3.25, -1.67, 0.2])
        # Mesh orijini kapının en alt noktası; merkez (bacak ortası) 0.762 m yukarıda.
        self.declare_parameter('gate_center_offset', [0.0, 0.0, 0.762])
        self.declare_parameter('max_gt_dt_s', 0.05)
        self.declare_parameter('output_dir', os.path.expanduser('~/gate_pnp_logs'))

        self.min_confidence = self.get_parameter('min_confidence').value
        self.edge_margin = self.get_parameter('edge_margin_px').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_gt_dt = self.get_parameter('max_gt_dt_s').value

        gx, gy, gz, gyaw = self.get_parameter('gate_world_pose').value
        offset = np.array(self.get_parameter('gate_center_offset').value, dtype=float)
        R_world_model = Rotation.from_euler('z', gyaw).as_matrix()
        self.T_world_gate = np.eye(4)
        self.T_world_gate[:3, :3] = R_world_model @ R_MODEL_GATE
        self.T_world_gate[:3, 3] = np.array([gx, gy, gz]) + R_world_model @ offset

        self.K = None
        self.dist_coeffs = None
        self.img_size = None
        self.camera_info_msg = None
        self.T_base_cam = {}                  # frame_id -> 4x4 (statik, bir kez alınır)
        self.gt_buffer = deque(maxlen=500)    # (stamp_s, T_world_base)
        self.first_gt_logged = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.columns = self._columns()
        out_dir = self.get_parameter('output_dir').value
        os.makedirs(out_dir, exist_ok=True)
        base = os.path.join(out_dir, datetime.now().strftime('gate_pnp_%Y%m%d_%H%M%S'))
        self.csv_path = base + '.csv'
        self.meta_path = base + '.json'
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.writer = csv.DictWriter(self.csv_file, fieldnames=self.columns)
        self.writer.writeheader()
        self.stats = {'rows': 0, 'pnp_ok': 0, 'no_gt': 0, 'err_center': [], 'err_yaw': []}

        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.camera_info_callback, 10)
        self.create_subscription(Odometry, self.get_parameter('gt_odom_topic').value,
                                 self.gt_callback, 50)
        self.create_subscription(DetectionArray, self.get_parameter('detections_topic').value,
                                 self.detection_callback, 10)

        self.get_logger().info(f'Kayıt: {self.csv_path}')

    # ------------------------------------------------------------------ CSV yapısı

    @staticmethod
    def _columns():
        cols = ['stamp_s', 'n_parts_detected', 'n_parts_used', 'parts_used']
        for name in PART_NAMES:
            cols += [f'{name}_{k}' for k in ('conf', 'cx', 'cy', 'w', 'h', 'used')]
        cols += ['fx', 'fy', 'cx', 'cy', 'img_w', 'img_h', 'gt_dt_s']
        cols += [f'veh_gt_{k}' for k in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
        for p in ('gt', 'est'):
            cols += [f'{p}_x', f'{p}_y', f'{p}_z', f'{p}_dist_m', f'{p}_bearing_deg',
                     f'{p}_yaw_deg', f'{p}_rvec_x', f'{p}_rvec_y', f'{p}_rvec_z']
            if p == 'gt':
                cols += ['pnp_ok']
        cols += ['reproj_rmse_px', 'err_x', 'err_y', 'err_z', 'err_center_m',
                 'err_yaw_deg', 'err_rot_deg']
        return cols

    @staticmethod
    def _pose_columns(prefix, center, R):
        rvec = Rotation.from_matrix(R).as_rotvec()
        return {
            f'{prefix}_x': center[0], f'{prefix}_y': center[1], f'{prefix}_z': center[2],
            f'{prefix}_dist_m': float(np.linalg.norm(center)),
            f'{prefix}_bearing_deg': math.degrees(math.atan2(center[0], center[2])),
            f'{prefix}_yaw_deg': relative_yaw_deg(R),
            f'{prefix}_rvec_x': rvec[0], f'{prefix}_rvec_y': rvec[1], f'{prefix}_rvec_z': rvec[2],
        }

    # ------------------------------------------------------------------ callbacks

    def camera_info_callback(self, msg: CameraInfo):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.img_size = (msg.width, msg.height)
        self.camera_info_msg = msg

    def gt_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self.gt_buffer.append((stamp, pose_to_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])))
        if not self.first_gt_logged:
            self.first_gt_logged = True
            self.get_logger().info(
                f'İlk ground truth pozu ({msg.header.frame_id}): '
                f'x={p.x:.2f} y={p.y:.2f} z={p.z:.2f}  '
                '(dünya pozu ise spawn noktasına, ~(-9, 5, -1), yakın olmalı)')

    def detection_callback(self, msg: DetectionArray):
        if self.K is None:
            self.get_logger().warn('camera_info bekleniyor.', throttle_duration_sec=2.0)
            return

        best = {CLASS_TO_PART[cls]: det for cls, det in best_detection_per_class(
            msg.detections, self.min_confidence, CLASS_TO_PART).items()}
        if not best:
            return                                    # kapı yok: satır yazma

        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        row = {'stamp_s': f'{stamp:.3f}', 'n_parts_detected': len(best)}

        # gate_estimation_node.build_correspondences ile aynı seçim
        obj_pts, img_pts, used = [], [], []
        for name, det in best.items():
            corners_px = bbox_corners_px(det)
            inside = is_inside_image(corners_px, *self.img_size, self.edge_margin)
            row.update({f'{name}_conf': det.confidence, f'{name}_cx': det.bbox_center_x,
                        f'{name}_cy': det.bbox_center_y, f'{name}_w': det.bbox_width,
                        f'{name}_h': det.bbox_height, f'{name}_used': int(inside)})
            if inside:
                obj_pts.append(PART_CORNERS_3D[name])
                img_pts.append(corners_px)
                used.append(name)
        row.update({'n_parts_used': len(used), 'parts_used': ';'.join(used),
                    'fx': self.K[0, 0], 'fy': self.K[1, 1], 'cx': self.K[0, 2],
                    'cy': self.K[1, 2], 'img_w': self.img_size[0], 'img_h': self.img_size[1]})

        # Ground truth
        gt = self.ground_truth_cam_gate(stamp, msg.header.frame_id)
        if gt is None:
            self.stats['no_gt'] += 1
            return
        T_cam_gate_gt, T_world_base, gt_dt = gt
        quat = Rotation.from_matrix(T_world_base[:3, :3]).as_quat()
        row['gt_dt_s'] = f'{gt_dt:.4f}'
        row.update({f'veh_gt_{k}': v for k, v in zip(
            ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'), [*T_world_base[:3, 3], *quat])})
        center_gt, R_gt = T_cam_gate_gt[:3, 3], T_cam_gate_gt[:3, :3]
        row.update(self._pose_columns('gt', center_gt, R_gt))

        # PnP
        pnp = None
        if used:
            obj = np.vstack(obj_pts)
            img = np.vstack(img_pts)
            pnp = solve_gate_pnp(self.K, self.dist_coeffs, obj, img)
        row['pnp_ok'] = int(pnp is not None)
        if pnp is not None:
            center_est, R_est = pnp
            row.update(self._pose_columns('est', center_est, R_est))
            row['reproj_rmse_px'] = self.reprojection_rmse(obj, img, center_est, R_est)
            err = center_est - center_gt
            err_yaw = wrap_deg(relative_yaw_deg(R_est) - relative_yaw_deg(R_gt))
            err_rot = math.degrees(Rotation.from_matrix(R_gt.T @ R_est).magnitude())
            row.update({'err_x': err[0], 'err_y': err[1], 'err_z': err[2],
                        'err_center_m': float(np.linalg.norm(err)),
                        'err_yaw_deg': err_yaw, 'err_rot_deg': err_rot})
            self.stats['pnp_ok'] += 1
            self.stats['err_center'].append(float(np.linalg.norm(err)))
            self.stats['err_yaw'].append(abs(err_yaw))

        self.writer.writerow({k: self._fmt(v) for k, v in row.items()})
        self.csv_file.flush()
        self.stats['rows'] += 1
        if self.stats['rows'] % 50 == 0:
            self.get_logger().info(f"{self.stats['rows']} satır, PnP ok: {self.stats['pnp_ok']}")

    # ------------------------------------------------------------------ yardımcılar

    @staticmethod
    def _fmt(v):
        if isinstance(v, (float, np.floating)):
            return f'{float(v):.6g}'
        return v

    def reprojection_rmse(self, obj, img, center, R):
        rvec, _ = cv2.Rodrigues(R)
        proj, _ = cv2.projectPoints(obj, rvec, center, self.K, self.dist_coeffs)
        return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))

    def ground_truth_cam_gate(self, stamp, cam_frame):
        """Kapının kamera çerçevesindeki gerçek pozu: (T_cam_gate, T_world_base, dt) ya da None."""
        if not self.gt_buffer:
            self.get_logger().warn('Ground truth (/odom) gelmiyor.', throttle_duration_sec=2.0)
            return None
        gt_stamp, T_world_base = min(self.gt_buffer, key=lambda s: abs(s[0] - stamp))
        dt = gt_stamp - stamp
        if abs(dt) > self.max_gt_dt:
            self.get_logger().warn(f'Ground truth zaman farkı büyük ({dt:.3f} s), atlandı. '
                                   'use_sim_time açık mı?', throttle_duration_sec=2.0)
            return None

        T_base_cam = self.camera_mount(cam_frame)
        if T_base_cam is None:
            return None
        T_world_cam = T_world_base @ T_base_cam
        return np.linalg.inv(T_world_cam) @ self.T_world_gate, T_world_base, dt

    def camera_mount(self, cam_frame):
        if cam_frame in self.T_base_cam:
            return self.T_base_cam[cam_frame]
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, cam_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f'TF yok ({self.base_frame} -> {cam_frame}): {e}',
                                   throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        T = pose_to_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
        self.T_base_cam[cam_frame] = T
        self.get_logger().info(f'Kamera montajı alındı: {self.base_frame} -> {cam_frame}')
        return T

    def write_metadata(self):
        meta = {
            'csv': os.path.basename(self.csv_path),
            'created': datetime.now().isoformat(timespec='seconds'),
            'frames': {
                'comparison': 'kamera optical (x sağ, y aşağı, z ileri)',
                'gate': 'x sağ, y aşağı, z geçiş yönü; orijin kapı merkezi',
                'camera_frame': next(iter(self.T_base_cam), None),
                'base_frame': self.base_frame,
            },
            'parameters': {
                'min_confidence': self.min_confidence,
                'edge_margin_px': self.edge_margin,
                'gate_world_pose_xyz_yaw': self.get_parameter('gate_world_pose').value,
                'gate_center_offset_model': self.get_parameter('gate_center_offset').value,
                'max_gt_dt_s': self.max_gt_dt,
                'pnp_method': 'cv2.solvePnP SOLVEPNP_IPPE, bbox köşeleri TL-TR-BR-BL',
            },
            'camera': None if self.camera_info_msg is None else {
                'K': self.K.tolist(), 'D': self.dist_coeffs.tolist(),
                'distortion_model': self.camera_info_msg.distortion_model,
                'width': self.img_size[0], 'height': self.img_size[1],
            },
            'T_base_cam': {k: v.tolist() for k, v in self.T_base_cam.items()},
            'T_world_gate': self.T_world_gate.tolist(),
            'gate_parts': list(GATE_PARTS_REGISTRY.values()),
            'columns': COLUMN_DOC,
            'summary': self.summary(),
        }
        with open(self.meta_path, 'w') as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)

    def summary(self):
        s = self.stats
        out = {'rows': s['rows'], 'pnp_ok': s['pnp_ok'], 'skipped_no_gt': s['no_gt']}
        if s['err_center']:
            ec, ey = np.array(s['err_center']), np.array(s['err_yaw'])
            out.update({
                'err_center_m_median': float(np.median(ec)),
                'err_center_m_p90': float(np.percentile(ec, 90)),
                'err_yaw_deg_abs_median': float(np.median(ey)),
                'err_yaw_deg_abs_p90': float(np.percentile(ey, 90)),
            })
        return out

    def close(self):
        self.csv_file.close()
        self.write_metadata()
        # Ctrl+C sonrası ROS context kapalı olabilir: logger yerine print
        print(f'[gate_pnp_recorder] Bitti. {self.summary()}', flush=True)
        print(f'[gate_pnp_recorder] CSV: {self.csv_path}', flush=True)
        print(f'[gate_pnp_recorder] Metadata: {self.meta_path}', flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = GatePnpRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # Ctrl+C sonrası context kapanınca gelen hatayı yut
            raise
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
