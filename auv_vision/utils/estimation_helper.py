#!/usr/bin/env python3
import numpy as np
import cv2


def part_point(det, part, K, dist_coeffs, object_points, image_points):
    #K:CameraInfo'dan gelen verinin matris hali
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]


    ok, rvec, tvec = cv2.solvePnP(
    object_points,
    image_points,
    K,
    dist_coeffs,
    flags=cv2.SOLVEPNP_IPPE
)

    if ok:
        # X, Y, Z = tvec.flatten()
        tvec = tvec.ravel()
        rvec = cv2.Rodrigues(rvec)


    # X = (det.bbox_center_x - cx) * Z / fx
    # Y = (det.bbox_center_y - cy) * Z / fy
    
    # sigma_Z = Z * part.sigma_px / det.bbox_height
    

    return tvec, rvec




# def rot_from_yaw(psi):
#     """Kapı çerçevesinden kamera optical çerçevesine dönüş (Y ekseni etrafında)."""
    
#     x_g = np.array([np.cos(psi), 0.0, np.sin(psi)])
#     # kapının X ekseni, kamerada
#     y_g = np.array([0.0, 1.0, 0.0])
#     z_g = np.cross(x_g, y_g)
#     return np.column_stack([x_g, y_g, z_g])




def fuse_center(parts, R, reject_m=0.3):
    """parts: [(offset_xyz, P_cam, sigma_Z), ...] -> (merkez, sigma) veya None"""
    
    cs = np.array([P - R @ off for off, P, _ in parts])
    ws = np.array([1.0 / s**2 for _, _, s in parts])
    med = np.median(cs, axis=0)
    keep = np.linalg.norm(cs - med, axis=1) < reject_m
    if not keep.any():
        return None
    c = np.average(cs[keep], axis=0, weights=ws[keep])
    sigma = 1.0 / np.sqrt(ws[keep].sum())
    # birleşik belirsizlik
    return c, sigma





























