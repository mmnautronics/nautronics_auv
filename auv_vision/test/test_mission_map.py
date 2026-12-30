import math

import numpy as np

from auv_vision.gate_detect_config import GATE_PARTS_REGISTRY
from utils.mission_map import part_position, PartSightings, rough_part_position, Trail

K = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]])
R_OC = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def test_left_leg_is_on_the_left_and_image_above_center():
    left, survey = GATE_PARTS_REGISTRY[0], GATE_PARTS_REGISTRY[1]
    np.testing.assert_allclose(
        part_position((5.0, 0.0, -1.0), 0.0, left['offset_x'], left['offset_y']),
        [5.0, 1.524, -1.0])
    assert part_position((5.0, 0.0, -1.0), 0.0, survey['offset_x'], survey['offset_y'])[2] > -1.0
    np.testing.assert_allclose(
        part_position((0.0, 0.0, 0.0), math.pi / 2, left['offset_x'], 0.0),
        [-1.524, 0.0, 0.0], atol=1e-9)


def test_rough_position_recovers_projected_part():
    t = np.array([1.0, 2.0, -1.0])
    true = np.array([5.0, 3.5, -1.3])
    cam = R_OC.T @ (true - t)
    u, v = (K @ cam)[:2] / cam[2]
    height = 1.2192
    got = rough_part_position(u, v, 600.0 * height / cam[2], height, K, [], R_OC, t)
    np.testing.assert_allclose(got, true, atol=1e-6)
    assert rough_part_position(u, v, 0.0, height, K, [], R_OC, t) is None


def test_sightings_median_and_visibility():
    s = PartSightings()
    assert s.position is None and not s.visible(0.0, 1.0)
    s.seen(10.0)
    for x in (1.0, 1.1, 50.0):
        s.add_position((x, 0.0, 0.0))
    assert s.position[0] == 1.1
    assert s.visible(10.5, 1.0) and not s.visible(12.0, 1.0)


def test_trail_skips_small_steps():
    trail = Trail(min_step=0.1)
    for x in (0.0, 0.05, 0.2):
        trail.add(x, 0.0, 0.0)
    assert list(trail.points) == [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0)]
