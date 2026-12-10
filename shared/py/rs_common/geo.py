"""Small-area geodesy around the mission origin.

The mission area is ≤ 10 ha, so a local tangent plane (equirectangular
approximation) is accurate to well under a centimetre. All mission logic works
in local ENU metres; WGS-84 is used only at the edges (mission file, MAVLink,
display).

Compact messages carry positions as ENU **decimetres** in int16 (±3276.7 m).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

EARTH_R = 6_371_000.0
DM_LIMIT = 32767


@dataclass(frozen=True)
class LatLon:
    lat: float
    lon: float

    def __post_init__(self) -> None:
        if not (-90.0 <= self.lat <= 90.0 and -180.0 <= self.lon <= 180.0):
            raise ValueError(f"invalid coordinate {self.lat}, {self.lon}")


@dataclass(frozen=True)
class EN:
    """East/north metres in the local frame."""

    e: float
    n: float

    def dist(self, other: EN) -> float:
        return math.hypot(self.e - other.e, self.n - other.n)

    def __add__(self, other: EN) -> EN:
        return EN(self.e + other.e, self.n + other.n)

    def __sub__(self, other: EN) -> EN:
        return EN(self.e - other.e, self.n - other.n)

    def scale(self, k: float) -> EN:
        return EN(self.e * k, self.n * k)

    def norm(self) -> float:
        return math.hypot(self.e, self.n)


class LocalFrame:
    """Conversion between WGS-84 and local ENU metres around ``origin``."""

    def __init__(self, origin: LatLon) -> None:
        self.origin = origin
        self._cos = math.cos(math.radians(origin.lat))

    def to_en(self, p: LatLon) -> EN:
        n = math.radians(p.lat - self.origin.lat) * EARTH_R
        e = math.radians(p.lon - self.origin.lon) * EARTH_R * self._cos
        return EN(e, n)

    def to_latlon(self, p: EN) -> LatLon:
        lat = self.origin.lat + math.degrees(p.n / EARTH_R)
        lon = self.origin.lon + math.degrees(p.e / (EARTH_R * self._cos))
        return LatLon(lat, lon)


def haversine_m(a: LatLon, b: LatLon) -> float:
    lat1, lon1, lat2, lon2 = map(math.radians, (a.lat, a.lon, b.lat, b.lon))
    h = math.sin((lat2 - lat1) / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) / 2) ** 2
    return 2 * EARTH_R * math.asin(min(1.0, math.sqrt(h)))


def to_dm(metres: float) -> int:
    """Metres → int16 decimetres. Raises if out of range (never wraps silently)."""
    v = round(metres * 10.0)
    if not -DM_LIMIT <= v <= DM_LIMIT:
        raise ValueError(f"{metres} m does not fit in int16 decimetres")
    return v


def to_dm_sat(metres: float) -> int:
    """Metres → int16 decimetres, saturated: for telemetry, where a wild value must not stop the sender."""
    if math.isnan(metres):
        return 0
    return max(-DM_LIMIT, min(DM_LIMIT, round(max(-1e6, min(1e6, metres)) * 10.0)))


def from_dm(dm: int) -> float:
    return dm / 10.0


def heading_to_u8(deg: float) -> int:
    return round((deg % 360.0) / 360.0 * 256) % 256


def u8_to_heading(v: int) -> float:
    return v * 360.0 / 256.0
