import pytest
from auv_c2.geo import LocalFrame
from auv_c2.plan import find_square, Plan, Square, SquareGeom, validate_plan, Waypoint

LAT0, LON0 = 40.72304, 29.82703
F = LocalFrame(LAT0, LON0)


def geo(e, n):
    return F.to_geo(e, n)


def make_plan(**kw):
    s1, s2, fin = geo(10, 10), geo(25, 20), geo(2, -1)
    d = dict(
        waypoints=[Waypoint('WP1', *s1), Waypoint('WP2', *s2), Waypoint('Varış', *fin)],
        squares=[Square('Kare 1', *s1, 4.0), Square('Kare 2', *s2, 6.0, 30.0)],
        start=Waypoint('Başlangıç', LAT0, LON0),
        finish=Waypoint('Varış', *fin),
    )
    d.update(kw)
    return Plan(**d)


def test_valid_plan():
    errors, warnings = validate_plan(make_plan())
    assert errors == [] and warnings == []


def test_missing_parts_are_errors():
    errors, _ = validate_plan(make_plan(finish=None, squares=[]))
    assert any('varış' in e for e in errors)
    assert any('2 kare' in e for e in errors)


def test_bad_coordinates():
    errors, _ = validate_plan(make_plan(waypoints=[Waypoint('x', 0.0, 0.0)]))
    assert any('geçersiz koordinat' in e for e in errors)
    far = make_plan(finish=Waypoint('Varış', LAT0 + 0.1, LON0))  # ~11 km away
    errors, _ = validate_plan(far)
    assert any('uzak' in e for e in errors)


def test_small_square_and_short_route_warn():
    p = make_plan(waypoints=[], squares=[Square('Kare 1', *geo(5, 5), 3.0),
                                         Square('Kare 2', *geo(9, 9), 4.0)])
    errors, warnings = validate_plan(p)
    assert errors == []
    assert any('3.0 m' in w for w in warnings)
    assert any('rota' in w for w in warnings)


def test_json_round_trip():
    p = make_plan()
    q = Plan.from_json(p.to_json())
    assert q == p


def test_square_contains_includes_border():
    s = SquareGeom('Kare 1', 0.0, 0.0, 4.0, 0.0)
    assert s.contains(0.0, 0.0)
    assert s.contains(2.0, 0.0)        # on the border line: accepted by the spec
    assert s.contains(2.0, 2.0)        # corner
    assert not s.contains(2.01, 0.0)
    assert s.contains(2.4, 0.0, margin=0.5)
    assert s.signed_distance(0.0, 0.0) == pytest.approx(-2.0)
    assert s.signed_distance(3.0, 0.0) == pytest.approx(1.0)


def test_rotated_square():
    s = SquareGeom('Kare 2', 0.0, 0.0, 4.0, 45.0)
    # A 45 deg square is a diamond: its corners lie on the axes at 2*sqrt(2).
    assert s.contains(2.8, 0.0)
    assert not s.contains(2.0, 2.0)
    for e, n in s.corners():
        assert s.contains(e, n)
        assert abs(e) == pytest.approx(2.828, abs=1e-3) or abs(n) == pytest.approx(2.828,
                                                                                   abs=1e-3)


def test_square_from_geo_and_find():
    p = make_plan()
    geoms = [SquareGeom.from_square(s, p.frame()) for s in p.squares]
    assert geoms[0].east == pytest.approx(10.0, abs=1e-6)
    assert find_square(geoms, 11.0, 9.0).name == 'Kare 1'
    assert find_square(geoms, 25.0, 22.5).name == 'Kare 2'
    assert find_square(geoms, 0.0, 0.0) is None
