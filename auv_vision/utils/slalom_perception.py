import math
from dataclasses import dataclass, field

import cv2
import numpy as np

RED = 'red'
WHITE = 'white'


@dataclass
class PipeCandidate:
    color: str
    x: int
    y: int
    w: int
    h: int
    u: float
    pixels: np.ndarray
    confidence: float = 1.0


@dataclass
class PipeObservation:
    color: str
    range_m: float
    sigma_range: float
    source: str
    center_cam: np.ndarray
    top_cam: np.ndarray
    bottom_cam: np.ndarray
    height_known: bool
    candidate: PipeCandidate = field(repr=False, default=None)


def box_candidate(color, cx, cy, bw, bh, conf, img_w, img_h, band_frac=0.34):
    x1 = int(max(0, math.floor(cx - bw / 2.0)))
    y1 = int(max(0, math.floor(cy - bh / 2.0)))
    x2 = int(min(img_w, math.ceil(cx + bw / 2.0)))
    y2 = int(min(img_h, math.ceil(cy + bh / 2.0)))
    if x2 <= x1 or y2 <= y1:
        return None
    half = max(1, int(round(0.5 * band_frac * (x2 - x1))))
    xc = int(round(min(max(cx, x1), x2 - 1)))
    xs, ys = np.meshgrid(np.arange(max(x1, xc - half), min(x2, xc + half + 1)),
                         np.arange(y1, y2))
    pixels = np.stack([xs.ravel(), ys.ravel()], axis=1)
    return PipeCandidate(color, x1, y1, x2 - x1, y2 - y1, float(cx), pixels, float(conf))


def candidates_from_detections(detections, class_map, min_conf, min_height_px, img_w, img_h,
                               band_frac=0.34):
    out = []
    for d in detections:
        color = class_map.get(d.class_name)
        if color is None or d.confidence < min_conf or d.bbox_height < min_height_px:
            continue
        cand = box_candidate(color, d.bbox_center_x, d.bbox_center_y, d.bbox_width,
                             d.bbox_height, d.confidence, img_w, img_h, band_frac)
        if cand is not None:
            out.append(cand)
    return out


def depth_to_meters(depth, scale):
    if depth.dtype == np.uint16:
        return depth.astype(np.float32) * scale
    return depth.astype(np.float32)


def range_from_depth(depth_m, pixels, img_size, min_range, max_range, percentile=30.0,
                     min_valid_frac=0.15):
    dh, dw = depth_m.shape[:2]
    iw, ih = img_size
    xs = np.clip((pixels[:, 0] * dw / iw).astype(int), 0, dw - 1)
    ys = np.clip((pixels[:, 1] * dh / ih).astype(int), 0, dh - 1)
    vals = depth_m[ys, xs]
    vals = vals[np.isfinite(vals) & (vals > min_range) & (vals < max_range)]
    if vals.size < max(3, int(min_valid_frac * len(pixels))):
        return None
    lo = np.percentile(vals, percentile)
    near = vals[vals <= lo + 0.15]
    return float(np.median(near)), float(np.std(near)), int(vals.size)


def range_from_size(cand, fy, pipe_length, img_h, edge_margin):
    if cand.y <= edge_margin or cand.y + cand.h >= img_h - edge_margin:
        return None
    return fy * pipe_length / max(cand.h, 1)


def back_project(u, v, z, K):
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])


def measure_pipe(cand, depth_m, K, img_size, params):
    img_w, img_h = img_size
    fy = K[1, 1]
    z_depth = None
    if depth_m is not None:
        z_depth = range_from_depth(depth_m, cand.pixels, img_size, params['min_range'],
                                   params['max_range'])
    z_size = range_from_size(cand, fy, params['pipe_length'], img_h, params['edge_margin_px'])
    if z_size is not None and not (params['min_range'] < z_size < params['max_range']):
        z_size = None

    sigma_size = None
    if z_size is not None:
        sigma_size = z_size * (2.0 / max(cand.h, 1) + params['size_rel_sigma'])
    sigma_depth = None
    if z_depth is not None:
        z_d, spread, _ = z_depth
        sigma_depth = params['depth_sigma0'] + params['depth_sigma2'] * z_d ** 2 + spread
        z_depth = z_d

    if z_depth is not None and z_size is not None:
        if abs(z_depth - z_size) <= params['fusion_rel_tol'] * z_size:
            w_d, w_s = 1.0 / sigma_depth ** 2, 1.0 / sigma_size ** 2
            z = (w_d * z_depth + w_s * z_size) / (w_d + w_s)
            sigma = math.sqrt(1.0 / (w_d + w_s))
            source = 'fused'
        else:
            z, sigma, source = z_depth, sigma_depth, 'depth'
    elif z_depth is not None:
        z, sigma, source = z_depth, sigma_depth, 'depth'
    elif z_size is not None:
        z, sigma, source = z_size, sigma_size, 'size'
    else:
        return None

    m = params['edge_margin_px']
    height_known = cand.y > m and cand.y + cand.h < img_h - m
    if height_known:
        length = cand.h * z / fy
        lo, hi = params.get('length_ratio', (0.5, 1.5))
        if not (lo * params['pipe_length'] <= length <= hi * params['pipe_length']):
            return None
    v_mid = cand.y + cand.h / 2.0
    return PipeObservation(
        color=cand.color, range_m=z, sigma_range=sigma, source=source,
        center_cam=back_project(cand.u, v_mid, z, K),
        top_cam=back_project(cand.u, cand.y, z, K),
        bottom_cam=back_project(cand.u, cand.y + cand.h, z, K),
        height_known=height_known, candidate=cand)


def ray_basis(p):
    r = p / max(np.linalg.norm(p), 1e-9)
    a = np.array([1.0, 0.0, 0.0]) if abs(r[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(a, r)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(r, e1)
    return np.stack([e1, e2, r], axis=1)


def observation_to_odom(obs, R_oc, t_oc, K):
    center = R_oc @ obs.center_cam + t_oc
    top = R_oc @ obs.top_cam + t_oc
    bottom = R_oc @ obs.bottom_cam + t_oc
    z = obs.range_m
    s_lat = max(z * 2.0 / K[0, 0], 0.01)
    cov_cam = np.diag([s_lat ** 2, s_lat ** 2, obs.sigma_range ** 2])
    cov_cam = ray_basis(obs.center_cam) @ cov_cam @ ray_basis(obs.center_cam).T
    cov = R_oc @ cov_cam @ R_oc.T
    return center, max(top[2], bottom[2]), min(top[2], bottom[2]), cov[:2, :2]


def depth_view(depth_m, max_range):
    d = np.nan_to_num(depth_m, nan=0.0, posinf=0.0, neginf=0.0)
    d = np.clip(d / max(max_range, 1e-3), 0.0, 1.0)
    img = cv2.applyColorMap((255 * (1.0 - d)).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[depth_m <= 0.0] = 0
    return img


def draw_debug(img, observations, rejected):
    img = img.copy()
    for cand in rejected:
        cv2.rectangle(img, (cand.x, cand.y), (cand.x + cand.w, cand.y + cand.h),
                      (128, 128, 128), 1)
    for obs in observations:
        c = obs.candidate
        color = (0, 0, 255) if obs.color == RED else (255, 255, 255)
        cv2.rectangle(img, (c.x, c.y), (c.x + c.w, c.y + c.h), color, 2)
        cv2.putText(img, f'{obs.range_m:.2f}m {obs.source[0]} {c.confidence:.2f}',
                    (c.x, max(c.y - 4, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
    return img
