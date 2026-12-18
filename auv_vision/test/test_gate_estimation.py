"""Kapı tahmini geometri yardımcıları için birim testleri."""

from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from auv_vision.gate_detect_config import GATE_PARTS_REGISTRY
from utils.estimation_helper import (
    bbox_corners_px,
    best_detection_per_class,
    is_inside_image,
    part_corners_3d,
    solve_gate_pnp,
    solve_gate_pose,
)

K = np.array([[600.0, 0.0, 640.0], [0.0, 600.0, 360.0], [0.0, 0.0, 1.0]])
GATE_OBJ_PTS = np.vstack([part_corners_3d(p) for p in GATE_PARTS_REGISTRY.values()])


def det(name, conf, cx=100.0, cy=100.0, w=20.0, h=40.0):
    return SimpleNamespace(class_name=name, confidence=conf, bbox_center_x=cx,
                           bbox_center_y=cy, bbox_width=w, bbox_height=h)


def test_part_corners_order_tl_tr_br_bl():
    tl, tr, br, bl = part_corners_3d(GATE_PARTS_REGISTRY[0])
    assert tr[0] > tl[0] and tr[1] == tl[1]
    assert br[0] == tr[0] and br[1] > tr[1]
    assert bl[0] == tl[0] and bl[1] == br[1]


def test_bbox_corners_px():
    np.testing.assert_allclose(bbox_corners_px(det('a', 1.0, cx=10, cy=20, w=4, h=6)),
                               [[8, 17], [12, 17], [12, 23], [8, 23]])


def test_best_detection_per_class_filters_and_keeps_first_on_tie():
    dets = [det('a', 0.6, cx=1), det('a', 0.9, cx=2), det('a', 0.9, cx=3),
            det('b', 0.4), det('unknown', 0.99)]
    best = best_detection_per_class(dets, 0.5, {'a', 'b'})
    assert list(best) == ['a']
    assert best['a'].bbox_center_x == 2


@pytest.mark.parametrize('cx, inside', [(100.0, True), (12.0, False), (1270.0, False)])
def test_is_inside_image(cx, inside):
    corners = bbox_corners_px(det('a', 1.0, cx=cx, w=20.0))
    assert is_inside_image(corners, 1280, 720, 3.0) == inside


def test_solve_gate_pnp_recovers_synthetic_pose():
    t_true = np.array([0.3, 0.2, 5.0])
    img, _ = cv2.projectPoints(GATE_OBJ_PTS, np.zeros(3), t_true, K, None)
    center, R = solve_gate_pnp(K, np.array([]), GATE_OBJ_PTS, img.reshape(-1, 2))
    np.testing.assert_allclose(center, t_true, atol=1e-6)
    np.testing.assert_allclose(R, np.eye(3), atol=1e-6)


def yolo_observations(R, t):
    """Parçaları izdüşürüp YOLO gibi eksene hizalı bbox köşelerine çevirir."""
    obs = []
    for p in GATE_PARTS_REGISTRY.values():
        pts = part_corners_3d(p)
        px, _ = cv2.projectPoints(pts, cv2.Rodrigues(R)[0], t, K, None)
        (x1, y1), (x2, y2) = px.reshape(-1, 2).min(0), px.reshape(-1, 2).max(0)
        obs.append((p['name'], pts, np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]])))
    return obs


def test_solve_gate_pose_front_view():
    t = np.array([0.2, 0.1, 5.0])
    pose = solve_gate_pose(yolo_observations(np.eye(3), t), K, None, max_rmse_px=10, min_parts=2)
    assert not pose['back']
    np.testing.assert_allclose(pose['center'], t, atol=1e-3)


def test_solve_gate_pose_back_view_mirrors_corners():
    """Arkadan bakış (kapı 180° dönük): aynalanmış köşelerle doğru poz bulunmalı."""
    R = Rotation.from_euler('y', 180.0, degrees=True).as_matrix()
    t = np.array([0.2, 0.1, 5.0])
    pose = solve_gate_pose(yolo_observations(R, t), K, None, max_rmse_px=10, min_parts=2)
    assert pose['back']
    np.testing.assert_allclose(pose['center'], t, atol=1e-3)
    assert Rotation.from_matrix(R.T @ pose['R']).magnitude() < np.radians(0.5)


def test_solve_gate_pose_drops_mislabelled_part():
    """Sınıfı karışmış tek parça (survey <-> sar) leave-one-out ile dışarıda kalmalı."""
    t = np.array([0.0, 0.0, 5.0])
    obs = yolo_observations(np.eye(3), t)
    names = [o[0] for o in obs]
    i, j = names.index('gate_survey_img'), names.index('gate_left_leg')
    obs[j] = (obs[j][0], obs[j][1], obs[i][2])          # bacak kutusu yerine resim kutusu
    pose = solve_gate_pose(obs, K, None, max_rmse_px=10, min_parts=2)
    assert 'gate_left_leg' not in pose['parts']
    np.testing.assert_allclose(pose['center'], t, atol=1e-2)


def test_solve_gate_pose_rejects_single_part_and_inconsistent():
    obs = yolo_observations(np.eye(3), np.array([0.0, 0.0, 5.0]))
    assert solve_gate_pose(obs[:1], K, None, max_rmse_px=10, min_parts=2) is None
    # Bölücü ile sol resmin kutuları karışmış: hiçbir pozla tutarlı değil
    by_name = {o[0]: o for o in obs}
    div, img = by_name['gate_divider'], by_name['gate_survey_img']
    swapped = [(div[0], div[1], img[2]), (img[0], img[1], div[2])]
    assert solve_gate_pose(swapped, K, None, max_rmse_px=10, min_parts=2) is None
