import math

import pytest
from auv_c2.geo import (Anchor, body_to_enu, enu_yaw_to_compass_deg, haversine_m,
                        LocalFrame, rotate)

# Roughly the pool origin used by auv_hardware/pixhawk_bridge2.py.
LAT0, LON0 = 40.72304, 29.82703


def test_round_trip_is_exact_over_the_field():
    f = LocalFrame(LAT0, LON0)
    for e, n in [(0, 0), (12.5, -3.25), (-250.0, 400.0), (800.0, 800.0)]:
        lat, lon = f.to_geo(e, n)
        e2, n2 = f.to_enu(lat, lon)
        assert e2 == pytest.approx(e, abs=1e-6)
        assert n2 == pytest.approx(n, abs=1e-6)


def test_local_distances_match_haversine():
    f = LocalFrame(LAT0, LON0)
    for e, n in [(4.0, 0.0), (0.0, 4.0), (300.0, -200.0)]:
        lat, lon = f.to_geo(e, n)
        d = haversine_m(LAT0, LON0, lat, lon)
        # different earth models: agree to 0.5 % (2 cm on a 4 m square side)
        assert d == pytest.approx(math.hypot(e, n), rel=5e-3)


def test_one_degree_of_latitude():
    f = LocalFrame(LAT0, LON0)
    _, n = f.to_enu(LAT0 + 0.001, LON0)
    assert n == pytest.approx(111.06, abs=0.1)  # 1e-3 deg latitude at 40.7 N


def test_east_is_positive_longitude():
    e, n = LocalFrame(LAT0, LON0).to_enu(LAT0, LON0 + 1e-4)
    assert e > 0 and n == pytest.approx(0.0, abs=1e-9)


def test_invalid_origin():
    with pytest.raises(ValueError):
        LocalFrame(95.0, 0.0)


@pytest.mark.parametrize('yaw_deg, compass', [(0, 90), (90, 0), (180, 270), (-90, 180),
                                               (45, 45)])
def test_compass(yaw_deg, compass):
    assert enu_yaw_to_compass_deg(math.radians(yaw_deg)) == pytest.approx(compass)


def test_body_to_enu():
    e, n = body_to_enu(1.0, 0.0, 90.0)   # heading east, 1 m forward
    assert (e, n) == pytest.approx((1.0, 0.0), abs=1e-12)
    e, n = body_to_enu(0.0, 1.0, 0.0)    # heading north, 1 m to starboard = east
    assert (e, n) == pytest.approx((1.0, 0.0), abs=1e-12)


def test_rotate():
    assert rotate(1.0, 0.0, 90.0) == pytest.approx((0.0, 1.0), abs=1e-12)


def test_anchor_maps_odom_to_start_and_back():
    a = Anchor(odom_x=10.0, odom_y=-5.0, east=0.0, north=0.0, rotation_deg=0.0)
    assert a.odom_to_enu(10.0, -5.0) == pytest.approx((0.0, 0.0))
    assert a.odom_to_enu(12.0, -5.0) == pytest.approx((2.0, 0.0))
    r = Anchor(odom_x=1.0, odom_y=1.0, east=3.0, north=4.0, rotation_deg=90.0)
    e, n = r.odom_to_enu(2.0, 1.0)       # +x in odom is +north after 90 deg
    assert (e, n) == pytest.approx((3.0, 5.0))
    assert r.enu_to_odom(e, n) == pytest.approx((2.0, 1.0))
