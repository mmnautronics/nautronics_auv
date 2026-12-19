"""Target detection confirmation and object position estimate. No ROS.

The object detector (YOLO, ``auv_vision``) runs on every frame. A single
frame is not trusted: the C2 reports a detection only after the target class
was seen in ``min_consecutive`` frames in a row, then keeps the best frame of
that streak as the snapshot. Detection is fully automatic; no operator input
exists anywhere in this chain (spec 7.3.1 "Obje Tespiti").
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geo import body_to_enu


@dataclass
class Candidate:
    stamp: float           # camera frame stamp [s]
    class_name: str
    confidence: float
    cx: float              # bbox centre [px]
    cy: float
    width: float           # bbox size [px]
    height: float
    distance: float = 0.0  # depth along the camera axis from a pose solver (tvec z), <=0 unknown
    bearing: float = 0.0   # horizontal angle of the bbox centre from the axis, + left [rad]

    @property
    def bbox_xywh(self) -> tuple[float, float, float, float]:
        return (self.cx - self.width / 2.0, self.cy - self.height / 2.0, self.width, self.height)


class TargetConfirmer:
    """N consecutive frames with the target class -> one confirmed detection."""

    def __init__(self, classes=(), min_confidence: float = 0.6, min_consecutive: int = 5,
                 max_gap_s: float = 1.0):
        self.classes = {c for c in classes if c}
        self.min_confidence = min_confidence
        self.min_consecutive = max(1, int(min_consecutive))
        self.max_gap_s = max_gap_s
        self.reset()

    def reset(self):
        self.streak: list[Candidate] = []
        self.confirmed: Candidate | None = None

    def best(self, candidates) -> Candidate | None:
        ok = [c for c in candidates
              if c.confidence >= self.min_confidence
              and (not self.classes or c.class_name in self.classes)]
        return max(ok, key=lambda c: c.confidence) if ok else None

    def feed(self, stamp: float, candidates) -> Candidate | None:
        """One detector frame. Returns the confirmed candidate once, then None."""
        if self.confirmed is not None:
            return None
        c = self.best(candidates)
        if c is None:
            self.streak = []
            return None
        if self.streak and stamp - self.streak[-1].stamp > self.max_gap_s:
            self.streak = []
        self.streak.append(c)
        if len(self.streak) < self.min_consecutive:
            return None
        self.confirmed = max(self.streak, key=lambda x: x.confidence)
        return self.confirmed


@dataclass
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float

    def bearing(self, u: float) -> float:
        """Horizontal angle of pixel column u from the optical axis, + to the left."""
        return math.atan2(self.cx - u, self.fx)

    @classmethod
    def from_k(cls, k) -> CameraModel | None:
        if k is None or len(k) < 9 or k[0] <= 0.0 or k[4] <= 0.0:
            return None
        return cls(float(k[0]), float(k[4]), float(k[2]), float(k[5]))


def estimate_object_enu(vehicle_en: tuple[float, float], heading_deg: float,
                        cand: Candidate, camera: str = 'forward',
                        model: CameraModel | None = None,
                        altitude_m: float | None = None,
                        camera_offset_fwd_m: float = 0.0) -> tuple[float, float, str]:
    """Estimated object (east, north) and a label of the method used.

    * ``range+bearing``: a pose solver gave the depth along the camera axis
      (``DetectedObject.distance`` = tvec z); the bearing of the bbox centre
      gives the sideways offset (forward camera).
    * ``bbox+altitude``: down-looking camera with intrinsics and a valid
      altitude: intersect the pixel ray with a flat seabed. Image top is the
      vehicle's forward direction, image right its starboard side.
    * ``vehicle_position``: nothing better available; the object is assumed
      below/near the vehicle (the camera only sees a few metres underwater).
    """
    ve, vn = vehicle_en
    fwd0 = camera_offset_fwd_m
    if camera == 'forward' and cand.distance > 0.0 and math.isfinite(cand.distance):
        fwd = fwd0 + cand.distance
        right = -cand.distance * math.tan(cand.bearing)
        de, dn = body_to_enu(fwd, right, heading_deg)
        return ve + de, vn + dn, 'range+bearing'
    if (camera == 'down' and model is not None and altitude_m is not None
            and math.isfinite(altitude_m) and altitude_m > 0.0):
        fwd = fwd0 + (model.cy - cand.cy) / model.fy * altitude_m
        right = (cand.cx - model.cx) / model.fx * altitude_m
        de, dn = body_to_enu(fwd, right, heading_deg)
        return ve + de, vn + dn, 'bbox+altitude'
    de, dn = body_to_enu(fwd0, 0.0, heading_deg)
    return ve + de, vn + dn, 'vehicle_position'
