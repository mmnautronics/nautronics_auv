#!/usr/bin/env python3
import math
import cv2
import numpy as np


def part_corners_3d(part):
    ox, oy = part['offset_x'], part['offset_y']
    hw, hh = part['width'] / 2.0, part['height'] / 2.0
    return np.array([
        [ox - hw, oy - hh, 0.0],
        [ox + hw, oy - hh, 0.0],
        [ox + hw, oy + hh, 0.0],
        [ox - hw, oy + hh, 0.0],
    ], dtype=np.float64)


def bbox_corners_px(det):
    x1 = det.bbox_center_x - det.bbox_width / 2.0
    x2 = det.bbox_center_x + det.bbox_width / 2.0
    y1 = det.bbox_center_y - det.bbox_height / 2.0
    y2 = det.bbox_center_y + det.bbox_height / 2.0
    return np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.float64)


def is_inside_image(corners_px, img_width, img_height, margin):
    x1, y1 = corners_px[0]
    x2, y2 = corners_px[2]
    return (x1 > margin and x2 < img_width - margin
            and y1 > margin and y2 < img_height - margin)


def best_detection_per_class(detections, min_confidence, class_names):
    best = {}
    for det in detections:
        if det.confidence < min_confidence or det.class_name not in class_names:
            continue
        current = best.get(det.class_name)
        if current is None or det.confidence > current.confidence:
            best[det.class_name] = det
    return best


def solve_gate_pnp(K, dist_coeffs, object_points, image_points):
    ok, rvec, tvec = cv2.solvePnP(
        object_points, image_points, K, dist_coeffs, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    R_cam_gate, _ = cv2.Rodrigues(rvec)   # Rodrigues (R, jacobian) döndürür
    return tvec.ravel(), R_cam_gate


def transform_to_odom(R_oc, t_oc, center_cam, cov_cam, R_cam_gate):
    center_odom = R_oc @ center_cam + t_oc
    cov_odom = R_oc @ cov_cam @ R_oc.T
    pass_dir_odom = R_oc @ R_cam_gate[:, 2]
    yaw_odom = math.atan2(pass_dir_odom[1], pass_dir_odom[0])
    return center_odom, cov_odom, yaw_odom
