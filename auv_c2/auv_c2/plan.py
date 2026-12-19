"""Mission plan model, validation and square geometry. No ROS.

A plan is what the C2 UI uploads before the start: the route, Kare 1/Kare 2,
the start point (datum of the local frame) and the finish point.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field

from .geo import LocalFrame, rotate

MIN_SQUARE_SIZE_M = 4.0        # spec 7.2.1: every square is at least 4 m x 4 m
DEFAULT_FINISH_RADIUS_M = 4.0  # spec 7.2.1: finish acceptance radius
MIN_ROUTE_POINTS = 3           # spec 7.2.3: a route of at least 3 points


@dataclass
class Waypoint:
    name: str
    lat: float
    lon: float


@dataclass
class Square:
    name: str
    lat: float
    lon: float
    size_m: float = MIN_SQUARE_SIZE_M
    rotation_deg: float = 0.0


@dataclass
class Plan:
    waypoints: list[Waypoint] = field(default_factory=list)
    squares: list[Square] = field(default_factory=list)
    start: Waypoint | None = None
    finish: Waypoint | None = None
    finish_radius_m: float = DEFAULT_FINISH_RADIUS_M

    def frame(self) -> LocalFrame:
        """Local east/north frame with its origin at the start point."""
        origin = self.start or self.finish
        if origin is None:
            raise ValueError('plan has neither a start nor a finish point')
        return LocalFrame(origin.lat, origin.lon)

    # ------------------------------------------------------------ (de)serialise
    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> 'Plan':
        def wp(x):
            if x is None:
                return None
            return Waypoint(str(x.get('name', '')), float(x['lat']), float(x['lon']))

        return cls(
            waypoints=[wp(w) for w in d.get('waypoints', [])],
            squares=[Square(str(s.get('name', f'Kare {i + 1}')), float(s['lat']),
                            float(s['lon']), float(s.get('size_m', MIN_SQUARE_SIZE_M)),
                            float(s.get('rotation_deg', 0.0)))
                     for i, s in enumerate(d.get('squares', []))],
            start=wp(d.get('start')),
            finish=wp(d.get('finish')),
            finish_radius_m=float(d.get('finish_radius_m', DEFAULT_FINISH_RADIUS_M)),
        )

    def to_json(self) -> str:
        return json.dumps(self.to_dict(), indent=2, ensure_ascii=False)

    @classmethod
    def from_json(cls, text: str) -> 'Plan':
        return cls.from_dict(json.loads(text))


def _valid_latlon(lat: float, lon: float) -> bool:
    return (math.isfinite(lat) and math.isfinite(lon)
            and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0
            and not (lat == 0.0 and lon == 0.0))


def validate_plan(plan: Plan, max_extent_m: float = 2000.0) -> tuple[list[str], list[str]]:
    """Return (errors, warnings). A plan with errors must be refused."""
    errors, warnings = [], []
    if plan.start is None:
        errors.append('başlangıç noktası yok')
    if plan.finish is None:
        errors.append('varış noktası yok')
    points = [('başlangıç', plan.start), ('varış', plan.finish)]
    points += [(w.name or f'WP{i + 1}', w) for i, w in enumerate(plan.waypoints)]
    points += [(s.name, s) for s in plan.squares]
    for label, p in points:
        if p is not None and not _valid_latlon(p.lat, p.lon):
            errors.append(f'{label}: geçersiz koordinat ({p.lat}, {p.lon})')
    if len(plan.squares) != 2:
        errors.append(f'2 kare bekleniyor, {len(plan.squares)} verildi')
    names = [s.name for s in plan.squares]
    if len(set(names)) != len(names):
        errors.append('kare adları tekrar ediyor')
    for s in plan.squares:
        if not (math.isfinite(s.size_m) and s.size_m > 0.0):
            errors.append(f'{s.name}: kenar uzunluğu geçersiz ({s.size_m})')
        elif s.size_m < MIN_SQUARE_SIZE_M:
            warnings.append(f'{s.name}: kenar {s.size_m} m < {MIN_SQUARE_SIZE_M} m (şartname)')
    if not (math.isfinite(plan.finish_radius_m) and plan.finish_radius_m > 0.0):
        errors.append(f'varış yarıçapı geçersiz ({plan.finish_radius_m})')
    elif plan.finish_radius_m != DEFAULT_FINISH_RADIUS_M:
        warnings.append(f'varış yarıçapı {plan.finish_radius_m} m (şartname: 4 m)')
    if len(plan.waypoints) < MIN_ROUTE_POINTS:
        warnings.append(f'rota {len(plan.waypoints)} noktalı (en az {MIN_ROUTE_POINTS} önerilir)')
    if not errors:
        frame = plan.frame()
        for label, p in points:
            if p is None:
                continue
            e, n = frame.to_enu(p.lat, p.lon)
            if math.hypot(e, n) > max_extent_m:
                errors.append(f'{label}: başlangıca {math.hypot(e, n):.0f} m uzak '
                              f'(> {max_extent_m:.0f} m), koordinatları kontrol edin')
    return errors, warnings


@dataclass(frozen=True)
class SquareGeom:
    """A square in the local east/north frame."""

    name: str
    east: float
    north: float
    size_m: float
    rotation_deg: float

    @classmethod
    def from_square(cls, sq: Square, frame: LocalFrame) -> 'SquareGeom':
        e, n = frame.to_enu(sq.lat, sq.lon)
        return cls(sq.name, e, n, sq.size_m, sq.rotation_deg)

    def local(self, east: float, north: float) -> tuple[float, float]:
        """Point in the square's own axes (u along its 'east' side, v along 'north')."""
        # rotation_deg is clockwise from north, i.e. a negative CCW rotation:
        # undo it by rotating the offset counter-clockwise.
        return rotate(east - self.east, north - self.north, self.rotation_deg)

    def signed_distance(self, east: float, north: float) -> float:
        """<0 inside, 0 on the border, >0 outside (metres to the border)."""
        u, v = self.local(east, north)
        h = self.size_m / 2.0
        dx, dy = abs(u) - h, abs(v) - h
        outside = math.hypot(max(dx, 0.0), max(dy, 0.0))
        return outside if outside > 0.0 else max(dx, dy)

    def contains(self, east: float, north: float, margin: float = 0.0) -> bool:
        """Inside or on the border (spec: marks on the border line count), plus margin."""
        return self.signed_distance(east, north) <= margin + 1e-9

    def corners(self) -> list[tuple[float, float]]:
        h = self.size_m / 2.0
        out = []
        for u, v in ((-h, -h), (h, -h), (h, h), (-h, h)):
            du, dv = rotate(u, v, -self.rotation_deg)
            out.append((self.east + du, self.north + dv))
        return out


def find_square(squares: list[SquareGeom], east: float, north: float,
                margin: float = 0.0) -> SquareGeom | None:
    """The square containing the point (closest centre wins if they overlap)."""
    inside = [s for s in squares if s.contains(east, north, margin)]
    if not inside:
        return None
    return min(inside, key=lambda s: math.hypot(east - s.east, north - s.north))
