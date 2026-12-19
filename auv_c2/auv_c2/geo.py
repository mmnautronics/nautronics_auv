"""WGS84 <-> local east/north conversion and heading helpers. No ROS.

The competition field is a few hundred metres across, so a local tangent
plane at the start point is exact to well under a centimetre: the error of
the flat-earth approximation grows with (distance / earth radius)^2.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

WGS84_A = 6378137.0                 # semi-major axis [m]
WGS84_F = 1.0 / 298.257223563       # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)  # first eccentricity squared
EARTH_MEAN_RADIUS = 6371008.8       # IUGG mean radius [m], for haversine


def radii(lat_deg: float) -> tuple[float, float]:
    """Meridional (M) and prime-vertical (N) radii of curvature at a latitude."""
    s = math.sin(math.radians(lat_deg))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    m = WGS84_A * (1.0 - WGS84_E2) / (w ** 3)
    n = WGS84_A / w
    return m, n


@dataclass(frozen=True)
class LocalFrame:
    """East/north tangent plane with its origin at (lat0, lon0)."""

    lat0: float
    lon0: float

    def __post_init__(self):
        if not (-90.0 <= self.lat0 <= 90.0) or not (-180.0 <= self.lon0 <= 180.0):
            raise ValueError(f'invalid origin {self.lat0}, {self.lon0}')

    @property
    def _scale(self) -> tuple[float, float]:
        m, n = radii(self.lat0)
        return m, n * math.cos(math.radians(self.lat0))

    def to_enu(self, lat: float, lon: float) -> tuple[float, float]:
        m, n_cos = self._scale
        dlon = (lon - self.lon0 + 540.0) % 360.0 - 180.0
        return math.radians(dlon) * n_cos, math.radians(lat - self.lat0) * m

    def to_geo(self, east: float, north: float) -> tuple[float, float]:
        m, n_cos = self._scale
        lat = self.lat0 + math.degrees(north / m)
        lon = self.lon0 + math.degrees(east / n_cos)
        lon = (lon + 540.0) % 360.0 - 180.0
        return lat, lon


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in metres (what the UI's distance ruler uses)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * EARTH_MEAN_RADIUS * math.asin(min(1.0, math.sqrt(a)))


def rotate(x: float, y: float, angle_deg: float) -> tuple[float, float]:
    """Rotate a 2-D vector counter-clockwise by angle_deg."""
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def enu_yaw_to_compass_deg(yaw_rad: float) -> float:
    """REP-103 ENU yaw (0 = east, counter-clockwise) -> compass (0 = north, clockwise)."""
    return (90.0 - math.degrees(yaw_rad)) % 360.0


def body_to_enu(forward: float, right: float, heading_deg: float) -> tuple[float, float]:
    """Body offset (forward, starboard) -> (east, north) for a compass heading."""
    h = math.radians(heading_deg)
    east = forward * math.sin(h) + right * math.cos(h)
    north = forward * math.cos(h) - right * math.sin(h)
    return east, north


@dataclass(frozen=True)
class Anchor:
    """Ties the vehicle's odometry frame to the local east/north frame.

    ``enu = (east, north) + R(rotation_deg) * (odom - (odom_x, odom_y))``

    ``rotation_deg`` turns odometry-frame vectors into east/north. It is 0 when
    the EKF's yaw is already referenced to true east (REP-103); otherwise it is
    the magnetic declination or the yaw offset of the odom frame.
    """

    odom_x: float
    odom_y: float
    east: float = 0.0
    north: float = 0.0
    rotation_deg: float = 0.0

    def odom_to_enu(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = rotate(x - self.odom_x, y - self.odom_y, self.rotation_deg)
        return self.east + dx, self.north + dy

    def enu_to_odom(self, east: float, north: float) -> tuple[float, float]:
        dx, dy = rotate(east - self.east, north - self.north, -self.rotation_deg)
        return self.odom_x + dx, self.odom_y + dy
