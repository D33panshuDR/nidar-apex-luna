"""Value objects every planner returns. Pure: no I/O, no protobuf."""
from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum
from itertools import pairwise

from rs_common.geo import LatLon, haversine_m


class PlanningError(Exception):
    """A planner cannot produce routes for the given inputs (bad area, too few lanes, ...)."""


class RouteEnd(StrEnum):
    """What the drone does after the last waypoint."""

    HOLD = "hold"
    RTL = "rtl"
    LAND = "land"


@dataclass(frozen=True, slots=True)
class Waypoint:
    """One point of a route.

    Attributes:
        pos: WGS-84 position.
        alt_rel_m: metres above home; 0 means "the drone's band altitude" (decided by rs_core).
        hold_s: seconds to wait at the waypoint before the next leg.
    """

    pos: LatLon
    alt_rel_m: float = 0.0
    hold_s: float = 0.0

    def __post_init__(self) -> None:
        if not (math.isfinite(self.alt_rel_m) and self.alt_rel_m >= 0):
            raise PlanningError(f"waypoint altitude must be >= 0, got {self.alt_rel_m}")
        if not (0 <= self.hold_s <= 600):
            raise PlanningError(f"waypoint hold must be 0..600 s, got {self.hold_s}")


@dataclass(frozen=True, slots=True)
class Route:
    """An ordered list of waypoints for one drone.

    Attributes:
        vehicle: callsign (or sysid) as rs_core knows it.
        waypoints: flown in order; rs_core accepts 1..500.
        on_end: action after the last waypoint.
        source: short label recorded in rs_core's events, e.g. "coverage".
    """

    vehicle: str
    waypoints: tuple[Waypoint, ...]
    on_end: RouteEnd = RouteEnd.HOLD
    source: str = ""

    def __post_init__(self) -> None:
        if not self.vehicle:
            raise PlanningError("route needs a vehicle")
        if not 1 <= len(self.waypoints) <= 500:
            raise PlanningError(f"route for {self.vehicle} needs 1..500 waypoints, got {len(self.waypoints)}")

    def length_m(self) -> float:
        """Horizontal length along the waypoints (not counting the leg from the drone's position)."""
        pts = [w.pos for w in self.waypoints]
        return sum(haversine_m(a, b) for a, b in pairwise(pts))
