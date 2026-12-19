import math

import pytest
from auv_c2.detection import CameraModel, Candidate, estimate_object_enu, TargetConfirmer


def cand(stamp, conf=0.9, cls='obje', **kw):
    d = dict(cx=320.0, cy=240.0, width=40.0, height=30.0)
    d.update(kw)
    return Candidate(stamp, cls, conf, **d)


def test_needs_consecutive_frames():
    c = TargetConfirmer(min_consecutive=3)
    assert c.feed(0.0, [cand(0.0)]) is None
    assert c.feed(0.1, [cand(0.1)]) is None
    hit = c.feed(0.2, [cand(0.2, conf=0.95)])
    assert hit is not None and hit.confidence == 0.95
    assert c.feed(0.3, [cand(0.3)]) is None    # reported once


def test_streak_breaks_on_miss_gap_and_low_confidence():
    c = TargetConfirmer(min_consecutive=3, min_confidence=0.6, max_gap_s=0.5)
    c.feed(0.0, [cand(0.0)])
    c.feed(0.1, [])
    c.feed(0.2, [cand(0.2)])
    c.feed(0.3, [cand(0.3, conf=0.5)])
    c.feed(0.4, [cand(0.4)])
    c.feed(2.0, [cand(2.0)])                   # gap > 0.5 s restarts the streak
    assert c.feed(2.1, [cand(2.1)]) is None
    assert c.feed(2.2, [cand(2.2)]) is not None


def test_class_filter_and_best_candidate():
    c = TargetConfirmer(classes=['obje'], min_consecutive=1)
    assert c.feed(0.0, [cand(0.0, cls='gate')]) is None
    hit = c.feed(0.1, [cand(0.1, conf=0.7), cand(0.1, conf=0.8, cls='gate'),
                       cand(0.1, conf=0.75)])
    assert hit.class_name == 'obje' and hit.confidence == 0.75
    c.reset()
    assert c.feed(0.2, [cand(0.2)]) is not None


def test_bbox_xywh():
    assert cand(0).bbox_xywh == (300.0, 225.0, 40.0, 30.0)


def test_range_bearing_forward_camera():
    c = cand(0, distance=2.0, bearing=0.0)
    e, n, how = estimate_object_enu((10.0, 5.0), 90.0, c)   # facing east
    assert how == 'range+bearing' and (e, n) == pytest.approx((12.0, 5.0))
    c = cand(0, distance=2.0, bearing=math.radians(45))     # 45 deg to the left
    e, n, _ = estimate_object_enu((0.0, 0.0), 0.0, c)       # facing north
    assert (e, n) == pytest.approx((-2.0, 2.0), abs=1e-9)
    model = CameraModel.from_k([500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1])
    assert model.bearing(320.0) == 0.0 and model.bearing(820.0) == pytest.approx(-math.pi / 4)


def test_down_camera_projection():
    model = CameraModel.from_k([500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1])
    # 100 px above the image centre at 2 m altitude -> 0.4 m forward.
    c = cand(0, cy=140.0)
    e, n, how = estimate_object_enu((0.0, 0.0), 0.0, c, camera='down', model=model,
                                    altitude_m=2.0)
    assert how == 'bbox+altitude' and (e, n) == pytest.approx((0.0, 0.4))
    c = cand(0, cx=420.0)                                   # 100 px right -> starboard
    e, n, _ = estimate_object_enu((0.0, 0.0), 0.0, c, camera='down', model=model,
                                  altitude_m=2.0)
    assert (e, n) == pytest.approx((0.4, 0.0))


def test_fallback_to_vehicle_position():
    e, n, how = estimate_object_enu((3.0, 4.0), 0.0, cand(0), camera='down', model=None,
                                    altitude_m=None)
    assert how == 'vehicle_position' and (e, n) == (3.0, 4.0)
    assert CameraModel.from_k([0] * 9) is None
