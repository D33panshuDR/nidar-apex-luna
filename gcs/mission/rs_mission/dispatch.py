"""Drop-point and drone choice (simplified from v1 gcs/allocator.py: one task per target, nearest drone)."""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from rs_common.geo import EN
from shapely.geometry import Point, Polygon


@dataclass(frozen=True, slots=True)
class DroneState:
    """What dispatch needs to know about one delivery drone."""

    callsign: str
    pos: EN
    connected: bool
    healthy: bool        # core health is not UNUSABLE
    battery_pct: float
    kits: int
    busy: bool           # has a task that is not final


def choose_drop_point(target: EN, others: Iterable[EN], safe: Polygon, offset_m: float,
                      approach_from: EN | None) -> EN | None:
    """A point ``offset_m`` from the person, inside ``safe``, at least ``offset_m`` from other people,
    closest to where the drone comes from. None if no such point exists."""
    others = list(others)
    best: tuple[float, EN] | None = None
    for i in range(16):
        a = 2 * math.pi * i / 16
        p = EN(target.e + offset_m * math.cos(a), target.n + offset_m * math.sin(a))
        if not safe.contains(Point(p.e, p.n)):
            continue
        if min((p.dist(o) for o in others), default=math.inf) < offset_m:
            continue
        cost = 0.0 if approach_from is None else p.dist(approach_from)
        if best is None or cost < best[0]:
            best = (cost, p)
    return None if best is None else best[1]


def drop_offset(base_offset_m: float, sigma_m: float) -> float:
    """Keep the kit clear of the person when the estimate is uncertain."""
    return base_offset_m + max(0.0, sigma_m - 0.5)


def pick_drone(drones: Sequence[DroneState], drop: EN, min_battery_pct: float,
               excluded: frozenset[str] = frozenset()) -> DroneState | None:
    """Nearest idle, connected, healthy drone with a kit and enough battery; None if there is none."""
    ok = [d for d in drones
          if d.connected and d.healthy and not d.busy and d.kits > 0 and d.battery_pct >= min_battery_pct
          and d.callsign not in excluded]
    return min(ok, key=lambda d: (d.pos.dist(drop), d.callsign), default=None)
