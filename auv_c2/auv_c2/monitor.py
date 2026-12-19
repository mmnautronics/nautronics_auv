"""Mission monitor: the C2's view of the mission, computed from real vehicle data. No ROS.

Feeds on the vehicle's own position estimate and depth and produces:

* the trail (seyir izi), frozen for good at the finish point (spec 7.3.1);
* square entry / exit events (Kare Giriş Bildirimi bonus);
* surfacing / diving events, surfacing count and time (GPS-on-vehicle limits);
* the mission timer and state (IDLE -> READY -> RUNNING -> FINISHED / ABORTED).

It never invents data: when no position arrives, nothing moves on the map.
The monitor does not command the vehicle either; the onboard mission tree
does that on its own after Start.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .plan import find_square, Plan, SquareGeom

# Keep in sync with auv_interfaces/msg/MissionEvent.msg (test_msg_sync.py checks it).
PLAN_UPLOADED = 0
MISSION_STARTED = 1
MISSION_ABORTED = 2
SQUARE_ENTERED = 3
SQUARE_EXITED = 4
SURFACED = 5
DIVED = 6
TARGET_DETECTED = 7
FINISH_REACHED = 8
TIME_LIMIT = 9
MISSION_RESET = 10
INFO = 11
WARNING = 12

# Keep in sync with auv_interfaces/msg/MissionStatus.msg.
IDLE = 0
READY = 1
RUNNING = 2
FINISHED = 3
ABORTED = 4
STATE_TEXT = {IDLE: 'PLAN YOK', READY: 'HAZIR', RUNNING: 'OTONOM',
              FINISHED: 'TAMAMLANDI', ABORTED: 'İPTAL'}

FINISH_TRIGGERS = ('surface_in_radius', 'enter_radius', 'external')

# Turkish case suffixes after a number, decided by how its last digit is read
# ("bir'e", "iki'ye", "üç'e", "dört'e", "beş'e", "altı'ya", "yedi'ye",
# "sekiz'e", "dokuz'a", "sıfır'a" / "bir'den", "üç'ten", "altı'dan" ...).
_DATIVE = {'0': "'a", '1': "'e", '2': "'ye", '3': "'e", '4': "'e", '5': "'e",
           '6': "'ya", '7': "'ye", '8': "'e", '9': "'a"}
_ABLATIVE = {'0': "'dan", '1': "'den", '2': "'den", '3': "'ten", '4': "'ten", '5': "'ten",
             '6': "'dan", '7': "'den", '8': "'den", '9': "'dan"}


def dative(name: str) -> str:
    """'Kare 1' -> "Kare 1'e", 'Kare 2' -> "Kare 2'ye"."""
    return name + _DATIVE.get(name[-1:], "'e") if name else name


def ablative(name: str) -> str:
    """'Kare 1' -> "Kare 1'den", 'Kare 3' -> "Kare 3'ten"."""
    return name + _ABLATIVE.get(name[-1:], "'den") if name else name


def mmss(seconds: float) -> str:
    if seconds is None or not math.isfinite(seconds) or seconds < 0:
        return '--:--'
    s = int(seconds)
    return f'{s // 60:02d}:{s % 60:02d}'


@dataclass
class Event:
    type: int
    stamp: float              # monitor time [s]
    mission_time: float       # seconds since Start, -1 before
    text: str
    square: str = ''
    east: float = math.nan
    north: float = math.nan


@dataclass
class MonitorConfig:
    time_limit_s: float = 600.0
    surface_depth_m: float = 0.3       # shallower than this counts as surfaced
    surface_hysteresis_m: float = 0.2  # must go deeper than depth + this to count as dived
    surface_debounce_s: float = 1.0
    square_exit_margin_m: float = 0.5  # hysteresis: leave a square only this far outside
    finish_trigger: str = 'surface_in_radius'
    finish_arm_margin_m: float = 1.0   # must have been this far outside the radius first
    trail_min_spacing_m: float = 0.2
    trail_max_points: int = 20000

    def __post_init__(self):
        if self.finish_trigger not in FINISH_TRIGGERS:
            raise ValueError(f'finish_trigger must be one of {FINISH_TRIGGERS}')


@dataclass
class TrailPoint:
    east: float
    north: float
    mission_time: float


@dataclass
class SquareState:
    geom: SquareGeom
    inside: bool = False
    entered: bool = False
    entry_time: float = -1.0
    surfaced: bool = False


@dataclass
class Snapshot:
    """Everything the status message needs."""

    state: int
    elapsed: float
    plan_loaded: bool
    position_valid: bool
    current_square: str
    squares: list = field(default_factory=list)
    surfaced: bool = False
    surface_count: int = 0
    surface_time: float = 0.0
    target_detected: bool = False
    target_square: str = ''
    distance_to_finish: float = math.nan
    finish_reached: bool = False
    trail_frozen: bool = False


class MissionMonitor:

    def __init__(self, config: MonitorConfig | None = None):
        self.cfg = config or MonitorConfig()
        self.plan: Plan | None = None
        self.frame = None
        self.finish_en: tuple[float, float] | None = None
        self.squares: list[SquareState] = []
        self.events: list[Event] = []
        self._reset_run()

    # ----------------------------------------------------------------- state
    def _reset_run(self):
        self.state = READY if self.plan is not None else IDLE
        self.start_time: float | None = None
        self.end_time: float | None = None
        self.trail: list[TrailPoint] = []
        self.trail_frozen = False
        self.position: tuple[float, float] | None = None
        self.depth: float | None = None
        self.last_update: float | None = None
        self.surfaced: bool | None = None   # unknown until the first depth
        self._surface_candidate_since: float | None = None
        self._has_dived = False
        self._surface_since: float | None = None
        self.surface_count = 0
        self.surface_time = 0.0
        self.finish_armed = False
        self.finish_reached = False
        self.time_limit_reported = False
        self.target_detected = False
        self.target_square = ''
        for sq in self.squares:
            sq.inside = sq.entered = sq.surfaced = False
            sq.entry_time = -1.0

    @property
    def running(self) -> bool:
        return self.state == RUNNING

    def mission_time(self, now: float) -> float:
        if self.start_time is None:
            return -1.0
        end = self.end_time if self.end_time is not None else now
        return max(0.0, end - self.start_time)

    def _emit(self, now, type_, text, square='', position=None) -> Event:
        e, n = position if position is not None else (self.position or (math.nan, math.nan))
        ev = Event(type_, now, self.mission_time(now), text, square, e, n)
        self.events.append(ev)
        return ev

    # ------------------------------------------------------------ commands
    def set_plan(self, plan: Plan, now: float, frame=None) -> tuple[bool, str]:
        """Load a plan. ``frame`` is the local frame positions are given in
        (default: origin at the plan's start point)."""
        if self.state == RUNNING:
            return False, 'görev sürerken plan değiştirilemez'
        frame = frame or plan.frame()
        self.frame = frame
        self.plan = plan
        self.squares = [SquareState(SquareGeom.from_square(s, frame)) for s in plan.squares]
        self.finish_en = frame.to_enu(plan.finish.lat, plan.finish.lon) if plan.finish else None
        if self.state in (IDLE, READY):
            self.state = READY
            for sq in self.squares:
                sq.inside = False
        names = ', '.join(s.name for s in plan.squares)
        self._emit(now, PLAN_UPLOADED, f'Görev planı yüklendi ({len(plan.waypoints)} WP; {names})')
        return True, 'plan yüklendi'

    def start(self, now: float) -> tuple[bool, str]:
        if self.state == RUNNING:
            return False, 'görev zaten sürüyor'
        if self.state in (FINISHED, ABORTED):
            return False, 'önceki görev bitti; önce sıfırlayın'
        if self.plan is None:
            return False, 'plan yüklenmedi'
        if self.position is None:
            return False, 'araç konumu yok'
        self.state = RUNNING
        self.start_time = now
        self._emit(now, MISSION_STARTED, 'Görev başlatıldı')
        self._append_trail(self.position, now, force=True)
        # Squares the vehicle already sits in at the start do not count as entered.
        for sq in self.squares:
            sq.inside = sq.geom.contains(*self.position)
        if self.finish_en is not None:
            self.finish_armed = self._finish_distance(self.position) > (
                self.plan.finish_radius_m + self.cfg.finish_arm_margin_m)
        return True, 'görev başladı'

    def abort(self, now: float, reason: str = '') -> tuple[bool, str]:
        if self.state != RUNNING:
            return False, 'çalışan görev yok'
        self._end(now, ABORTED)
        self._emit(now, MISSION_ABORTED, 'Görev iptal edildi' + (f' ({reason})' if reason else ''))
        return True, 'görev iptal edildi'

    def reset(self, now: float) -> tuple[bool, str]:
        if self.state == RUNNING:
            return False, 'görev sürerken sıfırlanamaz; önce iptal edin'
        position, depth = self.position, self.depth
        self.events = []
        self._reset_run()
        self.position, self.depth = position, depth
        self._emit(now, MISSION_RESET, 'Görev sıfırlandı')
        return True, 'sıfırlandı'

    def external_finish(self, now: float) -> bool:
        """The onboard mission reports that it reached the finish point."""
        if self.state != RUNNING or self.position is None:
            return False
        self._finish(now, 'görev ağacı bildirdi')
        return True

    # ------------------------------------------------------------- updates
    def update(self, now: float, east: float, north: float, depth: float | None) -> list[Event]:
        """New vehicle estimate: local east/north [m] and depth [m, positive down]."""
        first = len(self.events)
        self.position = (east, north)
        self.last_update = now
        if depth is not None and math.isfinite(depth):
            self.depth = depth
            self._update_surface(now, depth)
        if self.state != RUNNING:
            # Keep "current square" up to date without logging entries.
            for sq in self.squares:
                sq.inside = sq.geom.contains(east, north)
            return self.events[first:]

        self._append_trail(self.position, now)
        self._update_squares(now)
        self._update_finish(now)
        if (not self.time_limit_reported and self.cfg.time_limit_s > 0
                and self.mission_time(now) >= self.cfg.time_limit_s):
            self.time_limit_reported = True
            self._emit(now, TIME_LIMIT, f'Görev süresi doldu ({mmss(self.cfg.time_limit_s)})')
        return self.events[first:]

    def tick(self, now: float) -> list[Event]:
        """Time-only update (timer, surfacing time) when no new pose arrives."""
        first = len(self.events)
        if (self.state == RUNNING and not self.time_limit_reported and self.cfg.time_limit_s > 0
                and self.mission_time(now) >= self.cfg.time_limit_s):
            self.time_limit_reported = True
            self._emit(now, TIME_LIMIT, f'Görev süresi doldu ({mmss(self.cfg.time_limit_s)})')
        return self.events[first:]

    def report_detection(self, now: float, east: float, north: float,
                         class_name: str = 'obje') -> tuple[Event, str]:
        """Record the (first) confirmed target detection; returns (event, square name)."""
        sq = find_square([s.geom for s in self.squares], east, north)
        name = sq.name if sq else ''
        self.target_detected = True
        self.target_square = name
        where = f'({name})' if name else '(kare dışında)'
        ev = self._emit(now, TARGET_DETECTED, f'Obje tespit edildi {where}: {class_name}',
                        name, (east, north))
        return ev, name

    # ------------------------------------------------------------ internals
    def _append_trail(self, pos, now, force=False):
        if self.trail_frozen:
            return
        if self.trail and not force:
            last = self.trail[-1]
            if math.hypot(pos[0] - last.east, pos[1] - last.north) < self.cfg.trail_min_spacing_m:
                return
        self.trail.append(TrailPoint(pos[0], pos[1], self.mission_time(now)))
        if len(self.trail) > self.cfg.trail_max_points:
            # Thin the older half, keep the first point and the recent half intact.
            half = len(self.trail) // 2
            self.trail = self.trail[:1] + self.trail[1:half:2] + self.trail[half:]

    def _update_squares(self, now):
        e, n = self.position
        for sq in self.squares:
            if not sq.inside and sq.geom.contains(e, n):
                sq.inside = True
                if not sq.entered:
                    sq.entered = True
                    sq.entry_time = self.mission_time(now)
                self._emit(now, SQUARE_ENTERED,
                           f'{dative(sq.geom.name)} girildi - {mmss(self.mission_time(now))}',
                           sq.geom.name)
                if self.surfaced:
                    self._mark_square_surfaced(now, sq)
            elif sq.inside and not sq.geom.contains(e, n, self.cfg.square_exit_margin_m):
                sq.inside = False
                self._emit(now, SQUARE_EXITED, f'{ablative(sq.geom.name)} çıkıldı', sq.geom.name)

    def _mark_square_surfaced(self, now, sq):
        if not sq.surfaced and self._has_dived:
            sq.surfaced = True

    def _update_surface(self, now, depth):
        cfg = self.cfg
        if self.surfaced is None:
            self.surfaced = depth <= cfg.surface_depth_m
            return
        if self.surfaced:
            want_change = depth > cfg.surface_depth_m + cfg.surface_hysteresis_m
        else:
            want_change = depth <= cfg.surface_depth_m
        if not want_change:
            self._surface_candidate_since = None
            return
        if self._surface_candidate_since is None:
            self._surface_candidate_since = now
        if now - self._surface_candidate_since < cfg.surface_debounce_s:
            return
        self._surface_candidate_since = None
        self.surfaced = not self.surfaced
        if self.state != RUNNING:
            return
        if self.surfaced:
            self._on_surfaced(now)
        else:
            self._on_dived(now)

    def _on_surfaced(self, now):
        if not self._has_dived:
            return
        self.surface_count += 1
        self._surface_since = now
        sq = next((s for s in self.squares if s.inside), None)
        where = sq.geom.name if sq else ''
        if sq:
            self._mark_square_surfaced(now, sq)
            text = f'{where} - yüzeye çıkış ({self.surface_count}.)'
        elif (self.finish_armed and self.plan is not None
              and self._finish_distance(self.position) <= self.plan.finish_radius_m):
            text = f'Varış noktasında yüzeye çıkış ({self.surface_count}.)'
        else:
            text = f'Kare dışında yüzeye çıkış ({self.surface_count}.)'
        self._emit(now, SURFACED, text, where)
        self._update_finish(now)

    def _on_dived(self, now):
        if self._surface_since is not None:
            self.surface_time += now - self._surface_since
            self._surface_since = None
        first = not self._has_dived
        self._has_dived = True
        self._emit(now, DIVED, 'Dalış' + (' (ilk)' if first else ''))

    def _finish_distance(self, pos) -> float:
        if self.finish_en is None or pos is None:
            return math.nan
        return math.hypot(pos[0] - self.finish_en[0], pos[1] - self.finish_en[1])

    def _update_finish(self, now):
        if self.state != RUNNING or self.finish_en is None or self.position is None:
            return
        d = self._finish_distance(self.position)
        radius = self.plan.finish_radius_m
        if not self.finish_armed:
            if d > radius + self.cfg.finish_arm_margin_m:
                self.finish_armed = True
            return
        trigger = self.cfg.finish_trigger
        if d > radius or trigger == 'external':
            return
        if trigger == 'surface_in_radius' and not self.surfaced:
            return
        self._finish(now, f'{d:.1f} m')

    def _finish(self, now, why):
        self._append_trail(self.position, now, force=True)
        self.finish_reached = True
        self._end(now, FINISHED)
        self._emit(now, FINISH_REACHED,
                   f'Varış noktasına ulaşıldı ({why}) - seyir izi donduruldu')

    def _end(self, now, state):
        if self._surface_since is not None:
            self.surface_time += now - self._surface_since
            self._surface_since = None
        self.trail_frozen = True
        self.end_time = now
        self.state = state

    # ------------------------------------------------------------- output
    def snapshot(self, now: float, position_valid: bool = True) -> Snapshot:
        surface_time = self.surface_time
        if self.state == RUNNING and self._surface_since is not None:
            surface_time += now - self._surface_since
        current = next((s.geom.name for s in self.squares if s.inside), '')
        return Snapshot(
            state=self.state,
            elapsed=self.mission_time(now) if self.start_time is not None else 0.0,
            plan_loaded=self.plan is not None,
            position_valid=position_valid and self.position is not None,
            current_square=current,
            squares=[(s.geom.name, s.entered, s.entry_time, s.surfaced) for s in self.squares],
            surfaced=bool(self.surfaced),
            surface_count=self.surface_count,
            surface_time=surface_time,
            target_detected=self.target_detected,
            target_square=self.target_square,
            distance_to_finish=self._finish_distance(self.position),
            finish_reached=self.finish_reached,
            trail_frozen=self.trail_frozen,
        )
