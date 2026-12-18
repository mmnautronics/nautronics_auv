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
    R_cam_gate, _ = cv2.Rodrigues(rvec)
    return tvec.ravel(), R_cam_gate


def reprojection_rmse(K, dist_coeffs, object_points, image_points, center, R):
    rvec, _ = cv2.Rodrigues(R)
    proj, _ = cv2.projectPoints(object_points, rvec, center, K, dist_coeffs)
    diff = proj.reshape(-1, 2) - image_points
    return float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1))))


def refine_pose(K, dist_coeffs, object_points, image_points, center, R):
    rvec, _ = cv2.Rodrigues(R)
    tvec = np.asarray(center, dtype=np.float64).reshape(3, 1)
    rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, K, dist_coeffs, rvec, tvec)
    R_refined, _ = cv2.Rodrigues(rvec)
    return tvec.ravel(), R_refined


def mirror_corners_lr(corners_px):
    return corners_px[[1, 0, 3, 2]]


def solve_gate_pose(observations, K, dist_coeffs, max_rmse_px=None,
                    min_parts=1, leave_one_out=True, face_offset_m=0.0):
    if len(observations) < max(min_parts, 1):
        return None

    def best_for(subset):
        obj_axis = np.vstack([o for _, o, _ in subset])
        best = None
        for back in (False, True):
            obj = obj_axis + np.array([0.0, 0.0, face_offset_m if back else -face_offset_m])
            img = np.vstack([mirror_corners_lr(i) if back else i for _, _, i in subset])
            sol = solve_gate_pnp(K, dist_coeffs, obj, img)
            if sol is None:
                continue
            center, R = refine_pose(K, dist_coeffs, obj, img, *sol)
            if center[2] <= 0.0:
                continue
            rmse = reprojection_rmse(K, dist_coeffs, obj, img, center, R)
            if best is None or rmse < best['rmse_px']:
                best = {'center': center, 'R': R, 'rmse_px': rmse,
                        'parts': [n for n, _, _ in subset], 'back': back,
                        'object_points': obj, 'image_points': img}
        return best

    best = best_for(observations)
    too_large = (max_rmse_px is not None and best is not None
                 and best['rmse_px'] > max_rmse_px)
    if leave_one_out and (best is None or too_large) and len(observations) >= 3 \
            and len(observations) - 1 >= min_parts:
        for i in range(len(observations)):
            cand = best_for(observations[:i] + observations[i + 1:])
            if cand is not None and (best is None or cand['rmse_px'] < best['rmse_px']):
                best = cand

    if best is None:
        return None
    if max_rmse_px is not None and best['rmse_px'] > max_rmse_px:
        return None
    return best


def transform_to_odom(R_oc, t_oc, center_cam, cov_cam, R_cam_gate):
    center_odom = R_oc @ center_cam + t_oc
    cov_odom = R_oc @ cov_cam @ R_oc.T
    pass_dir_odom = R_oc @ R_cam_gate[:, 2]
    yaw_odom = math.atan2(pass_dir_odom[1], pass_dir_odom[0])
    return center_odom, cov_odom, yaw_odom


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def _residuals(K, dist_coeffs, object_points, image_points, center, R):
    rvec, _ = cv2.Rodrigues(R)
    proj, _ = cv2.projectPoints(object_points, rvec, center, K, dist_coeffs)
    return (proj.reshape(-1, 2) - image_points).ravel()


def pose_covariance(K, dist_coeffs, object_points, image_points, center, R,
                    sigma_min_px=1.0, eps=1e-6):
    center = np.asarray(center, dtype=np.float64).ravel()
    r0 = _residuals(K, dist_coeffs, object_points, image_points, center, R)
    J = np.zeros((r0.size, 6))
    for i in range(6):
        d = np.zeros(6)
        d[i] = eps
        plus, minus = [], []
        for sign, out in ((1.0, plus), (-1.0, minus)):
            dR, _ = cv2.Rodrigues(sign * d[:3])
            out.append(_residuals(K, dist_coeffs, object_points, image_points,
                                  center + sign * d[3:], dR @ R))
        J[:, i] = (plus[0] - minus[0]) / (2.0 * eps)
    dof = max(r0.size - 6, 1)
    sigma = max(math.sqrt(float(r0 @ r0) / dof), sigma_min_px)
    cov = sigma ** 2 * np.linalg.pinv(J.T @ J)
    return 0.5 * (cov + cov.T), sigma


def gate_measurement_odom(R_oc, t_oc, center_cam, R_cam_gate, cov_cam6):
    center_odom = R_oc @ center_cam + t_oc
    c = R_cam_gate[:, 2]
    d = R_oc @ c
    yaw = math.atan2(d[1], d[0])
    h = np.array([-d[1], d[0], 0.0]) / max(d[0] ** 2 + d[1] ** 2, 1e-9)
    G = np.zeros((4, 6))
    G[3, :3] = h @ (-R_oc @ skew(c))
    G[:3, 3:] = R_oc
    z = np.array([center_odom[0], center_odom[1], center_odom[2], yaw])
    cov = G @ cov_cam6 @ G.T
    return z, 0.5 * (cov + cov.T)
