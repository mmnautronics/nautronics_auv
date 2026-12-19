import math

import pytest
from auv_c2 import monitor as m
from auv_c2.geo import LocalFrame
from auv_c2.monitor import ablative, dative, MissionMonitor, MonitorConfig, mmss
from auv_c2.plan import Plan, Square, Waypoint

LAT0, LON0 = 40.72304, 29.82703
F = LocalFrame(LAT0, LON0)
K1, K2, FIN = (10.0, 10.0), (25.0, 20.0), (2.0, -1.0)


def make_plan():
    return Plan(
        waypoints=[Waypoint('WP1', *F.to_geo(*K1)), Waypoint('WP2', *F.to_geo(*K2)),
                   Waypoint('Varış', *F.to_geo(*FIN))],
        squares=[Square('Kare 1', *F.to_geo(*K1), 4.0), Square('Kare 2', *F.to_geo(*K2), 4.0)],
        start=Waypoint('Başlangıç', LAT0, LON0),
        finish=Waypoint('Varış', *F.to_geo(*FIN)),
    )


class Sim:
    """Drives the monitor along straight legs at 0.5 m/s, 10 Hz (test fixture)."""

    def __init__(self, mon, t=0.0):
        self.mon, self.t, self.pos, self.depth = mon, t, (0.0, 0.0), 0.0

    def step(self, dt=0.1):
        self.t += dt
        return self.mon.update(self.t, self.pos[0], self.pos[1], self.depth)

    def hold(self, seconds, depth=None):
        if depth is not None:
            self.depth = depth
        out = []
        for _ in range(int(round(seconds / 0.1))):
            out += self.step()
        return out

    def go(self, target, speed=0.5):
        out = []
        e0, n0 = self.pos
        d = math.hypot(target[0] - e0, target[1] - n0)
        steps = max(1, int(d / (speed * 0.1)))
        for i in range(1, steps + 1):
            f = i / steps
            self.pos = (e0 + f * (target[0] - e0), n0 + f * (target[1] - n0))
            out += self.step()
        return out


def types(events):
    return [e.type for e in events]


@pytest.fixture
def run():
    mon = MissionMonitor(MonitorConfig())
    ok, _ = mon.set_plan(make_plan(), 0.0)
    assert ok and mon.state == m.READY
    sim = Sim(mon)
    sim.hold(1.0)                     # at the start point, on the surface
    ok, msg = mon.start(sim.t)
    assert ok, msg
    return mon, sim


def test_cannot_start_without_plan_or_position():
    mon = MissionMonitor()
    assert mon.start(0.0)[0] is False
    mon.set_plan(make_plan(), 0.0)
    assert mon.start(0.0) == (False, 'araç konumu yok')


def test_full_mission(run):
    mon, sim = run
    ev = sim.hold(2.0, depth=1.5)                 # dive at the start
    assert types(ev) == [m.DIVED]
    ev = sim.go(K1)
    assert m.SQUARE_ENTERED in types(ev)
    entered = next(e for e in ev if e.type == m.SQUARE_ENTERED)
    assert entered.square == 'Kare 1' and entered.text.startswith("Kare 1'e girildi")
    ev = sim.hold(3.0, depth=0.1)                 # surface inside Kare 1
    surf = [e for e in ev if e.type == m.SURFACED]
    assert len(surf) == 1 and surf[0].square == 'Kare 1'
    sim.hold(2.0, depth=1.5)
    ev = sim.go(K2)
    texts = [e.text for e in ev]
    assert "Kare 1'den çıkıldı" in texts
    assert any(t.startswith("Kare 2'ye girildi") for t in texts)
    sim.hold(3.0, depth=0.1)
    sim.hold(2.0, depth=1.5)

    ev, square = mon.report_detection(sim.t, 25.5, 19.0, 'obje')
    assert square == 'Kare 2' and ev.type == m.TARGET_DETECTED

    snap = mon.snapshot(sim.t)
    assert [s[1] for s in snap.squares] == [True, True]
    assert [s[3] for s in snap.squares] == [True, True]
    assert snap.surface_count == 2
    assert snap.surface_time == pytest.approx(6.0, abs=0.5)

    ev = sim.go(FIN)                              # back underwater: not finished yet
    assert m.FINISH_REACHED not in types(ev)
    assert mon.state == m.RUNNING
    ev = sim.hold(3.0, depth=0.1)                 # surface at the finish
    assert m.FINISH_REACHED in types(ev)
    assert any(e.text.startswith('Varış noktasında yüzeye çıkış') for e in ev)
    assert mon.state == m.FINISHED and mon.trail_frozen
    last = mon.trail[-1]
    assert (last.east, last.north) == pytest.approx(FIN, abs=1e-6)

    # Nothing is drawn after the finish mark, whatever the vehicle does.
    n = len(mon.trail)
    sim.go((30.0, 30.0))
    assert len(mon.trail) == n
    elapsed = mon.snapshot(sim.t).elapsed
    sim.hold(5.0)
    assert mon.snapshot(sim.t).elapsed == pytest.approx(elapsed)


def test_finish_not_triggered_at_the_start(run):
    mon, sim = run
    # The start point is inside the finish radius: staying there must not finish.
    sim.hold(3.0, depth=1.0)
    sim.hold(3.0, depth=0.1)
    assert mon.state == m.RUNNING and not mon.trail_frozen


def test_enter_radius_trigger():
    mon = MissionMonitor(MonitorConfig(finish_trigger='enter_radius'))
    mon.set_plan(make_plan(), 0.0)
    sim = Sim(mon)
    sim.step()
    mon.start(sim.t)
    sim.depth = 1.5
    sim.go((20.0, 0.0))
    ev = sim.go(FIN)
    assert m.FINISH_REACHED in types(ev) and mon.trail_frozen
    d = math.hypot(mon.trail[-1].east - FIN[0], mon.trail[-1].north - FIN[1])
    assert d <= 4.0 + 1e-6


def test_external_finish(run):
    mon, sim = run
    sim.go((5.0, 5.0))
    assert mon.external_finish(sim.t)
    assert mon.state == m.FINISHED and mon.trail_frozen


def test_abort_freezes_trail_and_refuses_new_plan(run):
    mon, sim = run
    assert mon.set_plan(make_plan(), sim.t)[0] is False   # running: plan locked
    sim.go((5.0, 0.0))
    ok, _ = mon.abort(sim.t)
    assert ok and mon.state == m.ABORTED and mon.trail_frozen
    n = len(mon.trail)
    sim.go((10.0, 0.0))
    assert len(mon.trail) == n
    assert mon.start(sim.t)[0] is False                   # needs a reset first
    assert mon.reset(sim.t)[0]
    assert mon.state == m.READY and mon.trail == [] and types(mon.events) == [m.MISSION_RESET]


def test_reset_refused_while_running(run):
    mon, sim = run
    assert mon.reset(sim.t)[0] is False


def test_trail_spacing(run):
    mon, sim = run
    n = len(mon.trail)
    sim.hold(5.0)                         # not moving: no new points
    assert len(mon.trail) == n
    sim.go((2.0, 0.0))
    gaps = [b.east - a.east for a, b in zip(mon.trail, mon.trail[1:])]
    assert all(0.2 - 1e-9 <= g <= 0.25 + 1e-9 for g in gaps)  # 0.2 m spacing, 5 cm steps
    assert mon.trail[-1].east >= 1.75


def test_trail_is_thinned_not_truncated():
    mon = MissionMonitor(MonitorConfig(trail_max_points=100, trail_min_spacing_m=0.01))
    mon.set_plan(make_plan(), 0.0)
    sim = Sim(mon)
    sim.step()
    mon.start(sim.t)
    sim.go((50.0, 0.0))
    assert len(mon.trail) <= 100
    assert mon.trail[0].east == pytest.approx(0.0, abs=1e-9)
    assert mon.trail[-1].east == pytest.approx(50.0)


def test_time_limit_event_once(run):
    mon, sim = run
    ev = mon.tick(sim.t + 599.0)
    assert ev == []
    ev = mon.tick(sim.t + 600.5)
    assert types(ev) == [m.TIME_LIMIT] and '10:00' in ev[0].text
    assert mon.tick(sim.t + 700.0) == []


def test_surface_debounce_and_initial_surface_not_counted(run):
    mon, sim = run
    sim.hold(0.5, depth=1.5)              # shorter than the 1 s debounce
    sim.hold(0.5, depth=0.0)
    assert mon.surface_count == 0 and not mon._has_dived
    sim.hold(2.0, depth=1.5)
    assert mon._has_dived
    sim.hold(0.4, depth=0.2)              # blip
    sim.hold(1.0, depth=1.5)
    assert mon.surface_count == 0


def test_detection_outside_squares(run):
    mon, sim = run
    _, square = mon.report_detection(sim.t, 100.0, 100.0)
    assert square == ''
    assert 'kare dışında' in mon.events[-1].text


def test_turkish_suffixes():
    assert dative('Kare 1') == "Kare 1'e"
    assert dative('Kare 2') == "Kare 2'ye"
    assert ablative('Kare 1') == "Kare 1'den"
    assert ablative('Kare 3') == "Kare 3'ten"
    assert mmss(341.9) == '05:41' and mmss(-1) == '--:--'


def test_plan_in_a_different_frame():
    # datum_mode fixed: positions are relative to a datum 10 m west of the start.
    datum = LocalFrame(*F.to_geo(-10.0, 0.0))
    mon = MissionMonitor()
    mon.set_plan(make_plan(), 0.0, frame=datum)
    assert mon.squares[0].geom.east == pytest.approx(K1[0] + 10.0, abs=1e-6)
    assert mon.finish_en == pytest.approx((FIN[0] + 10.0, FIN[1]), abs=1e-6)
