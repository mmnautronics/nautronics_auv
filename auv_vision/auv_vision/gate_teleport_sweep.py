#!/usr/bin/env python3
"""
Aracı kapının önünde rastgele pozlara ışınlar (Gazebo set_pose servisi).

gate_pnp_recorder ile birlikte çalıştırılır: bu node aracı taşır, recorder her karede
PnP sonucunu ground truth ile karşılaştırıp CSV'ye yazar. Ground truth her kare için
/odom'dan okunduğu için ışınlamadan sonraki küçük sürüklenme sonucu bozmaz.

Örnekleme (kapı modeli çerçevesinde, kapının önü = model -X tarafı):
  * mesafe       : [min_dist, max_dist] m, kapı merkezinden
  * bakış açısı  : kapı normaline göre ±max_view_angle_deg (kapıyı açılı görmek için)
  * derinlik     : kapı merkezi yüksekliği ± depth_jitter_m, [min_z, max_z] içinde
  * heading      : kapı merkezine bakış ± heading_jitter_deg (kapı kadrajda kaymış olsun)

Kullanım (sim açıkken, ayrı terminalde):
  ros2 run auv_vision gate_teleport_sweep --ros-args -p use_sim_time:=true -p samples:=300
"""
import math
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class GateTeleportSweep(Node):

    def __init__(self):
        super().__init__('gate_teleport_sweep')

        self.declare_parameter('world', 'robosub_2026')
        self.declare_parameter('model', 'prototype_vehicle')
        # gate_pnp_recorder ile aynı: robosub_2026.world kapı pozu [x, y, z, yaw]
        self.declare_parameter('gate_world_pose', [-5.0, 3.25, -1.67, 0.2])
        self.declare_parameter('gate_center_offset', [0.0, 0.0, 0.762])
        self.declare_parameter('samples', 300)
        self.declare_parameter('dwell_s', 1.5)          # her pozda bekleme (sim zamanı)
        self.declare_parameter('min_dist', 2.0)
        self.declare_parameter('max_dist', 10.0)
        self.declare_parameter('max_view_angle_deg', 50.0)
        self.declare_parameter('depth_jitter_m', 0.5)
        self.declare_parameter('heading_jitter_deg', 15.0)
        self.declare_parameter('min_z', -2.0)           # havuz tabanı -2.13
        self.declare_parameter('max_z', -0.3)           # yüzeyin altında kal
        self.declare_parameter('seed', 0)
        self.declare_parameter('return_to_start', True)

        p = {n: self.get_parameter(n).value for n in (
            'world', 'model', 'samples', 'dwell_s', 'min_dist', 'max_dist',
            'max_view_angle_deg', 'depth_jitter_m', 'heading_jitter_deg',
            'min_z', 'max_z', 'seed', 'return_to_start')}
        self.p = p
        self.service = f"/world/{p['world']}/set_pose"
        self.rng = np.random.default_rng(p['seed'])

        gx, gy, gz, gyaw = self.get_parameter('gate_world_pose').value
        offset = np.array(self.get_parameter('gate_center_offset').value, dtype=float)
        self.R_world_model = Rotation.from_euler('z', gyaw).as_matrix()
        self.gate_center = np.array([gx, gy, gz]) + self.R_world_model @ offset

    def sample_pose(self):
        p = self.p
        dist = self.rng.uniform(p['min_dist'], p['max_dist'])
        view = math.radians(self.rng.uniform(-p['max_view_angle_deg'], p['max_view_angle_deg']))
        # Kapının önü: model -X yönü; view ile kapı normali etrafında döndür
        offset_model = np.array([-dist * math.cos(view), dist * math.sin(view), 0.0])
        pos = self.gate_center + self.R_world_model @ offset_model
        pos[2] = float(np.clip(self.gate_center[2] + self.rng.uniform(-1, 1) * p['depth_jitter_m'],
                               p['min_z'], p['max_z']))

        to_gate = self.gate_center - pos
        yaw = math.atan2(to_gate[1], to_gate[0])
        yaw += math.radians(self.rng.uniform(-p['heading_jitter_deg'], p['heading_jitter_deg']))
        return pos, yaw, dist, math.degrees(view)

    def set_pose(self, pos, yaw):
        q = Rotation.from_euler('z', yaw).as_quat()   # x, y, z, w
        req = (f'name: "{self.p["model"]}" '
               f'position {{x: {pos[0]:.4f} y: {pos[1]:.4f} z: {pos[2]:.4f}}} '
               f'orientation {{x: {q[0]:.6f} y: {q[1]:.6f} z: {q[2]:.6f} w: {q[3]:.6f}}}')
        try:
            out = subprocess.run(
                ['gz', 'service', '-s', self.service, '--reqtype', 'gz.msgs.Pose',
                 '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req],
                capture_output=True, text=True, timeout=5.0)
        except subprocess.TimeoutExpired:
            return False
        return 'data: true' in out.stdout

    def wait_sim(self, seconds):
        """Sim zamanında bekle (RTF < 1 olsa da her pozda aynı sayıda kare gelsin)."""
        start = self.get_clock().now()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.get_clock().now() - start).nanoseconds * 1e-9 >= seconds:
                return

    def run(self):
        n = self.p['samples']
        self.get_logger().info(
            f"{n} poz, her biri {self.p['dwell_s']} s. Kapı merkezi: {self.gate_center.round(2)}")
        start_pose = None
        if self.p['return_to_start']:
            start_pose = self.current_model_pose()

        failed = 0
        for i in range(n):
            pos, yaw, dist, view = self.sample_pose()
            if not self.set_pose(pos, yaw):
                failed += 1
                self.get_logger().warn(f'set_pose başarısız ({i + 1}/{n})')
                continue
            if (i + 1) % 10 == 0 or i == 0:
                self.get_logger().info(
                    f'{i + 1}/{n}  mesafe={dist:.1f} m  açı={view:+.0f}°  z={pos[2]:.2f}')
            self.wait_sim(self.p['dwell_s'])

        if start_pose is not None:
            self.set_pose(*start_pose)
        self.get_logger().info(f'Bitti. Başarısız ışınlama: {failed}/{n}')

    def current_model_pose(self):
        """Başlangıç pozu (gz model -p çıktısından); okunamazsa None."""
        try:
            out = subprocess.run(['gz', 'model', '-m', self.p['model'], '-p'],
                                 capture_output=True, text=True, timeout=10.0).stdout
            nums = [line.strip().strip('[]').split() for line in out.splitlines()
                    if line.strip().startswith('[')]
            xyz = np.array(nums[-2], dtype=float)
            yaw = float(nums[-1][2])
            return xyz, yaw
        except (subprocess.TimeoutExpired, IndexError, ValueError):
            self.get_logger().warn('Başlangıç pozu okunamadı, sonda geri dönülmeyecek.')
            return None


def main(args=None):
    rclpy.init(args=args)
    node = GateTeleportSweep()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():          # Ctrl+C sonrası context kapanınca gelen hatayı yut
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
