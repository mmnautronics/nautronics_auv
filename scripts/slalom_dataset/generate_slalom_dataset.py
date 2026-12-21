#!/usr/bin/env python3
import argparse
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
from scipy.spatial.transform import Rotation

WORLD_NAME = 'prototype_world'
CLASSES = ['red_pipe', 'white_pipe']
PIPE_LENGTH = 0.9
PIPE_RADIUS = 0.0127
POOL_X = (-10.0, 14.0)
POOL_Y = (-27.5, 21.5)
FLOOR_Z = -2.13
LAYOUT_X = (-6.0, 10.0)
LAYOUT_Y = (-20.0, 12.0)

PIPE_SDF = '''
    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>{r}</radius><length>{l}</length></cylinder></geometry>
          <material><ambient>{c}</ambient><diffuse>{c}</diffuse></material>
        </visual>
      </link>
    </model>'''

CAMERA_SDF = '''
    <model name="datacam">
      <static>true</static>
      <pose>0 0 -1 0 0 0</pose>
      <link name="link">
        <sensor name="datacam" type="rgbd_camera">
          <camera>
            <horizontal_fov>{hfov}</horizontal_fov>
            <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>60</far></clip>
            <depth_camera><clip><near>0.05</near><far>60</far></clip></depth_camera>
            <noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise>
          </camera>
          <always_on>true</always_on>
          <update_rate>30</update_rate>
          <visualize>false</visualize>
          <topic>/datacam</topic>
        </sensor>
      </link>
    </model>'''


def build_world(src, dst, hfov, width, height):
    text = open(src).read()
    text = re.sub(r'\s*<include>\s*<uri>model://robosub_slalom</uri>.*?</include>', '', text,
                  flags=re.S)
    text = re.sub(r'<real_time_factor>[^<]*</real_time_factor>',
                  '<real_time_factor>0</real_time_factor>', text)
    text = re.sub(r'<real_time_update_rate>[^<]*</real_time_update_rate>',
                  '<real_time_update_rate>0</real_time_update_rate>', text)
    models = [CAMERA_SDF.format(hfov=hfov, w=width, h=height)]
    for i in range(9):
        color = '1 0 0 1' if i % 3 == 1 else '1 1 1 1'
        models.append(PIPE_SDF.format(name=f'pipe_{i}', x=100 + i, y=100, z=-1.5,
                                      r=PIPE_RADIUS, l=PIPE_LENGTH, c=color))
    text = text.replace('</world>', '\n'.join(models) + '\n  </world>')
    with open(dst, 'w') as f:
        f.write(text)


def quat_msg(msg, R):
    q = Rotation.from_matrix(R).as_quat()
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q


def pose_msg(name, xyz, R=None):
    msg = Pose()
    msg.name = name
    msg.position.x, msg.position.y, msg.position.z = map(float, xyz)
    if R is None:
        msg.orientation.w = 1.0
    else:
        quat_msg(msg, R)
    return msg


class Sim:

    def __init__(self, world_file, log_file):
        self.log = open(log_file, 'w')
        self.proc = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', world_file],
                                     stdout=self.log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        self.node = Node()
        self.lock = threading.Condition()
        self.rgb = None
        self.depth = None
        self.info = None
        self.sim_time = 0.0
        self.node.subscribe(Image, '/datacam/image', self._on_rgb)
        self.node.subscribe(Image, '/datacam/depth_image', self._on_depth)
        self.node.subscribe(CameraInfo, '/datacam/camera_info', self._on_info)
        self.node.subscribe(Clock, f'/world/{WORLD_NAME}/clock', self._on_clock)

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    def _on_rgb(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        with self.lock:
            self.rgb = (self._stamp(msg), img.copy())
            self.lock.notify_all()

    def _on_depth(self, msg):
        img = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        with self.lock:
            self.depth = (self._stamp(msg), img.copy())
            self.lock.notify_all()

    def _on_info(self, msg):
        self.info = msg

    def _on_clock(self, msg):
        self.sim_time = msg.sim.sec + msg.sim.nsec * 1e-9

    def wait_ready(self, timeout=120.0):
        start = time.time()
        while time.time() - start < timeout:
            if self.info is not None and self.rgb is not None and self.depth is not None:
                return True
            if self.proc.poll() is not None:
                return False
            time.sleep(0.2)
        return False

    def set_poses(self, poses):
        req = Pose_V()
        for p in poses:
            req.pose.add().CopyFrom(p)
        ok, rep = self.node.request(f'/world/{WORLD_NAME}/set_pose_vector', req, Pose_V,
                                    Boolean, 2000)
        if not (ok and rep.data):
            for p in poses:
                self.node.request(f'/world/{WORLD_NAME}/set_pose', p, Pose, Boolean, 2000)

    def frame_after(self, t_cmd, settle=0.1, timeout=5.0):
        deadline = time.time() + timeout
        with self.lock:
            while time.time() < deadline:
                if (self.rgb is not None and self.depth is not None
                        and self.rgb[0] >= t_cmd + settle
                        and abs(self.rgb[0] - self.depth[0]) < 1e-6):
                    return self.rgb[1], self.depth[1]
                self.lock.wait(0.05)
        return None

    def close(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
        self.log.close()


def random_layout(rng):
    yaw = rng.uniform(-math.pi, math.pi)
    d = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-d[1], d[0]])
    origin = np.array([rng.uniform(*LAYOUT_X), rng.uniform(*LAYOUT_Y)])
    half = rng.uniform(0.9, 1.7)
    spacing = rng.uniform(1.0, 2.6, size=3)
    spacing[0] = 0.0
    zig = rng.uniform(-1.0, 1.0, size=3)
    base_bottom = rng.uniform(-2.05, -1.1)
    pipes = []
    s = 0.0
    for k in range(3):
        s += spacing[k]
        center = origin + s * d + zig[k] * n
        red_shift = rng.uniform(-0.15, 0.15)
        for j, (lat, color) in enumerate(((-half, 'white'), (red_shift, 'red'), (half, 'white'))):
            xy = center + lat * n + rng.normal(0.0, 0.05, 2)
            bottom = float(np.clip(base_bottom + rng.normal(0.0, 0.25), FLOOR_Z + 0.05, -1.0))
            pipes.append({'id': 3 * k + j, 'color': color, 'x': float(xy[0]), 'y': float(xy[1]),
                          'z_bottom': bottom, 'z_top': bottom + PIPE_LENGTH})
    return {'yaw': yaw, 'origin': origin.tolist(), 'half_width': half,
            'spacing': spacing.tolist(), 'pipes': pipes}


def layout_poses(layout):
    out = []
    for p in layout['pipes']:
        out.append(pose_msg(f'pipe_{p["id"]}', (p['x'], p['y'], p['z_bottom'] + PIPE_LENGTH / 2)))
    return out


def camera_R(yaw, pitch, roll):
    return Rotation.from_euler('ZYX', [yaw, pitch, roll]).as_matrix()


def random_camera(layout, rng):
    pipes = layout['pipes']
    mode = rng.random()
    if mode < 0.55:
        target = pipes[rng.integers(len(pipes))]
        tx, ty = target['x'], target['y']
    elif mode < 0.9:
        k = rng.integers(3)
        group = pipes[3 * k:3 * k + 3]
        tx = float(np.mean([p['x'] for p in group]))
        ty = float(np.mean([p['y'] for p in group]))
    else:
        tx = float(np.mean([p['x'] for p in pipes])) + rng.normal(0, 4)
        ty = float(np.mean([p['y'] for p in pipes])) + rng.normal(0, 4)
    for _ in range(50):
        r = float(np.exp(rng.uniform(math.log(0.4), math.log(9.0))))
        if rng.random() < 0.7:
            bearing = layout['yaw'] + math.pi + rng.normal(0.0, math.radians(35))
        else:
            bearing = rng.uniform(-math.pi, math.pi)
        cx, cy = tx + r * math.cos(bearing), ty + r * math.sin(bearing)
        if not (POOL_X[0] < cx < POOL_X[1] and POOL_Y[0] < cy < POOL_Y[1]):
            continue
        if min(math.hypot(cx - p['x'], cy - p['y']) for p in pipes) < 0.25:
            continue
        cz = rng.uniform(-1.9, -0.3)
        yaw = math.atan2(ty - cy, tx - cx) + rng.normal(0.0, math.radians(15))
        pitch = float(np.clip(rng.normal(0.0, math.radians(6)), -0.3, 0.3))
        roll = float(np.clip(rng.normal(0.0, math.radians(3)), -0.15, 0.15))
        return np.array([cx, cy, cz]), yaw, pitch, roll
    return None


def intrinsics(info):
    K = np.array(info.intrinsics.k).reshape(3, 3)
    return K[0, 0], K[1, 1], K[0, 2], K[1, 2]


def project_pipes(layout, cam_t, cam_R, depth, K, width, height, samples=80):
    fx, fy, cx, cy = K
    labels = []
    for p in layout['pipes']:
        zs = np.linspace(p['z_bottom'], p['z_top'], samples)
        pts = np.stack([np.full(samples, p['x']), np.full(samples, p['y']), zs], axis=1)
        link = (pts - cam_t) @ cam_R
        zo = link[:, 0]
        xo = -link[:, 1]
        yo = -link[:, 2]
        front = zo > 0.05
        if not front.any():
            continue
        u = np.where(front, fx * xo / np.maximum(zo, 1e-6) + cx, -1)
        v = np.where(front, fy * yo / np.maximum(zo, 1e-6) + cy, -1)
        inside = front & (u >= 0) & (u < width) & (v >= 0) & (v < height)
        if inside.sum() < 3:
            continue
        visible = np.zeros(samples, dtype=bool)
        for i in np.nonzero(inside)[0]:
            ui, vi = int(u[i]), int(v[i])
            patch = depth[vi, max(ui - 1, 0):min(ui + 2, width)]
            patch = patch[np.isfinite(patch)]
            if patch.size and np.min(np.abs(patch - zo[i])) < max(0.06, 0.03 * zo[i]):
                visible[i] = True
        if visible.sum() < 3:
            continue
        hw = np.maximum(fx * PIPE_RADIUS / zo[visible], 1.0)
        step = 0.5 * abs(v[1] - v[0]) if samples > 1 else 0.0
        x1 = float(np.min(u[visible] - hw)) - 0.5
        x2 = float(np.max(u[visible] + hw)) + 0.5
        y1 = float(np.min(v[visible])) - step
        y2 = float(np.max(v[visible])) + step
        x1, x2 = max(0.0, x1), min(float(width), x2)
        y1, y2 = max(0.0, y1), min(float(height), y2)
        if y2 - y1 < 8.0 or x2 - x1 < 1.0:
            continue
        labels.append({
            'pipe': p['id'], 'cls': CLASSES.index(f'{p["color"]}_pipe'),
            'box': [x1, y1, x2, y2], 'dist': float(np.mean(zo[visible])),
            'visible_frac': float(visible.sum() / inside.sum()),
            'in_image_frac': float(inside.sum() / samples),
        })
    return labels


def underwater(rgb, depth, rng, p):
    if rng.random() > p['aug_prob']:
        return rgb, None
    d = np.where(np.isfinite(depth), depth, 60.0).astype(np.float32)
    base = rng.uniform(0.04, 0.30)
    beta = base * np.array([rng.uniform(1.5, 3.0), rng.uniform(0.6, 1.0), rng.uniform(0.4, 0.8)])
    veil = np.array([rng.uniform(0.0, 0.15), rng.uniform(0.25, 0.55), rng.uniform(0.35, 0.65)])
    veil *= rng.uniform(0.6, 1.2)
    gain = rng.uniform(0.6, 1.3)
    gamma = rng.uniform(0.8, 1.25)
    J = (rgb.astype(np.float32) / 255.0) * gain
    t = np.exp(-d[..., None] * beta[None, None, :])
    out = J * t + veil[None, None, :] * (1.0 - t)
    out = np.clip(out, 0.0, 1.0) ** gamma
    if rng.random() < 0.5:
        out = cv2.GaussianBlur(out, (0, 0), rng.uniform(0.3, 1.2))
    noise = rng.uniform(0.0, 0.025)
    out = out + rng.normal(0.0, noise, out.shape)
    out = (np.clip(out, 0.0, 1.0) * 255).astype(np.uint8)
    return out, {'beta': beta.round(4).tolist(), 'veil': veil.round(3).tolist(),
                 'gain': round(gain, 3), 'gamma': round(gamma, 3), 'noise': round(noise, 4)}


def contrast_ok(label, aug, min_t):
    if aug is None:
        return True
    return math.exp(-label['dist'] * aug['beta'][1]) >= min_t


def yolo_line(label, width, height):
    x1, y1, x2, y2 = label['box']
    return (f'{label["cls"]} {(x1 + x2) / 2 / width:.6f} {(y1 + y2) / 2 / height:.6f} '
            f'{(x2 - x1) / width:.6f} {(y2 - y1) / height:.6f}')


def draw(img, labels):
    out = img.copy()
    for lab in labels:
        x1, y1, x2, y2 = (int(round(v)) for v in lab['box'])
        color = (0, 0, 255) if lab['cls'] == 0 else (255, 255, 0)
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 1)
        cv2.putText(out, f'{CLASSES[lab["cls"]][0]} {lab["dist"]:.1f}m', (x1, max(y1 - 3, 9)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.expanduser('~/Desktop/slalom_dataset'))
    ap.add_argument('--world', required=True)
    ap.add_argument('--frames', type=int, default=4000)
    ap.add_argument('--per-layout', type=int, default=12)
    ap.add_argument('--val-every', type=int, default=7)
    ap.add_argument('--aug-prob', type=float, default=0.8)
    ap.add_argument('--min-contrast', type=float, default=0.08)
    ap.add_argument('--previews', type=int, default=200)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--hfov', type=float, default=1.2)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--overwrite', action='store_true')
    args = ap.parse_args()

    if os.path.exists(args.out):
        if not args.overwrite:
            sys.exit(f'{args.out} zaten var (--overwrite)')
        shutil.rmtree(args.out)
    for split in ('train', 'val'):
        os.makedirs(os.path.join(args.out, 'images', split))
        os.makedirs(os.path.join(args.out, 'labels', split))
    os.makedirs(os.path.join(args.out, 'preview'))
    world_file = os.path.join(args.out, 'generator_world.sdf')
    build_world(args.world, world_file, args.hfov, args.width, args.height)

    rng = np.random.default_rng(args.seed)
    sim = Sim(world_file, os.path.join(args.out, 'gz_sim.log'))
    meta = open(os.path.join(args.out, 'meta.jsonl'), 'w')
    params = {'aug_prob': args.aug_prob}
    count = 0
    stats = {'images': 0, 'empty': 0, 'labels': [0, 0], 'dist': [], 'dropped_contrast': 0}
    start = time.time()
    try:
        if not sim.wait_ready():
            sys.exit('gz sim kamera verisi gelmedi, gz_sim.log dosyasına bak')
        K = intrinsics(sim.info)
        preview_every = max(1, args.frames // max(args.previews, 1))
        layout_id = 0
        while count < args.frames:
            layout = random_layout(rng)
            sim.set_poses(layout_poses(layout))
            split = 'val' if layout_id % args.val_every == 0 else 'train'
            for k in range(args.per_layout):
                if count >= args.frames:
                    break
                cam = random_camera(layout, rng)
                if cam is None:
                    continue
                cam_t, yaw, pitch, roll = cam
                R = camera_R(yaw, pitch, roll)
                t_cmd = sim.sim_time
                sim.set_poses([pose_msg('datacam', cam_t, R)])
                frame = sim.frame_after(t_cmd)
                if frame is None:
                    continue
                rgb, depth = frame
                labels = project_pipes(layout, cam_t, R, depth, K, args.width, args.height)
                img, aug = underwater(rgb, depth, rng, params)
                kept = [lab for lab in labels if contrast_ok(lab, aug, args.min_contrast)]
                stats['dropped_contrast'] += len(labels) - len(kept)
                name = f'L{layout_id:04d}_{k:02d}'
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                cv2.imwrite(os.path.join(args.out, 'images', split, name + '.jpg'), bgr,
                            [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(70, 96))])
                with open(os.path.join(args.out, 'labels', split, name + '.txt'), 'w') as f:
                    f.write('\n'.join(yolo_line(lab, args.width, args.height) for lab in kept))
                if count % preview_every == 0:
                    cv2.imwrite(os.path.join(args.out, 'preview', name + '.jpg'), draw(bgr, kept))
                meta.write(json.dumps({
                    'image': f'images/{split}/{name}.jpg', 'layout': layout_id,
                    'camera': {'xyz': cam_t.round(3).tolist(), 'yaw': round(yaw, 4),
                               'pitch': round(pitch, 4), 'roll': round(roll, 4)},
                    'augment': aug, 'labels': kept,
                    'layout_params': {kk: layout[kk]
                                      for kk in ('yaw', 'origin', 'half_width', 'spacing')},
                }) + '\n')
                stats['images'] += 1
                stats['empty'] += not kept
                for lab in kept:
                    stats['labels'][lab['cls']] += 1
                    stats['dist'].append(lab['dist'])
                count += 1
                if count % 100 == 0:
                    rate = count / (time.time() - start)
                    print(f'{count}/{args.frames} kare, {rate:.1f} kare/s', flush=True)
            layout_id += 1
    finally:
        meta.close()
        sim.close()

    with open(os.path.join(args.out, 'data.yaml'), 'w') as f:
        f.write(f'path: {os.path.abspath(args.out)}\ntrain: images/train\nval: images/val\n'
                'names:\n  0: red_pipe\n  1: white_pipe\n')
    dist = np.array(stats['dist'])
    summary = {
        'images': stats['images'], 'empty_images': stats['empty'], 'layouts': layout_id,
        'red_pipe': stats['labels'][0], 'white_pipe': stats['labels'][1],
        'dropped_for_contrast': stats['dropped_contrast'],
        'dist_percentiles_m': {q: round(float(np.percentile(dist, q)), 2)
                               for q in (5, 25, 50, 75, 95)} if dist.size else {},
        'seconds': round(time.time() - start, 1),
    }
    with open(os.path.join(args.out, 'stats.json'), 'w') as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
