"""Lawnmower (boustrophedon) coverage of a polygon, split between several drones.

The area is cut into one equal-area strip per drone across its long axis; each strip is flown as parallel
lanes along the long axis, alternating direction. Lanes are ``spacing_m`` apart at most (set it from the
camera swath and side overlap). Geometry is done in a local east/north frame with shapely.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from itertools import pairwise

from rs_common.geo import EN, LatLon, LocalFrame
from shapely import affinity
from shapely.geometry import LineString, MultiLineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry

from .route import PlanningError, Route, RouteEnd, Waypoint

_BISECT_STEPS = 60


def plan_coverage(area: Sequence[LatLon], vehicles: Sequence[str], spacing_m: float, frame: LocalFrame,
                  start: LatLon | None = None, alt_rel_m: float = 0.0, margin_m: float = 0.0,
                  on_end: RouteEnd = RouteEnd.RTL) -> list[Route]:
    """Plan one coverage route per drone over ``area``.

    Args:
        area: polygon vertices (at least 3, not closed); the region to search.
        vehicles: callsigns; strip ``i`` goes to ``vehicles[i]``.
        spacing_m: maximum distance between neighbouring lanes (> 0).
        frame: local frame for the geometry; use the mission origin.
        start: where the drones start (the pad); each route begins at the lane end nearest to it.
            Defaults to the frame origin.
        alt_rel_m: altitude for every waypoint; 0 lets rs_core use each drone's band.
        margin_m: shrink the area by this much first, so lanes stay clear of the boundary.
        on_end: action after the last waypoint.

    Returns:
        One route per vehicle, in the order of ``vehicles``.

    Raises:
        PlanningError: invalid inputs, or an area too small for the margin or the number of drones.

    Example:
        >>> frame = LocalFrame(LatLon(-35.3632, 149.1652))
        >>> sq = [LatLon(-35.3625, 149.1645), LatLon(-35.3625, 149.1660), LatLon(-35.3640, 149.1660),
        ...       LatLon(-35.3640, 149.1645)]
        >>> [r.vehicle for r in plan_coverage(sq, ["S1", "S2"], 20, frame)]
        ['S1', 'S2']
    """
    if not vehicles:
        raise PlanningError("no vehicles to plan for")
    if len(set(vehicles)) != len(vehicles):
        raise PlanningError(f"vehicles repeated: {list(vehicles)}")
    if not (math.isfinite(spacing_m) and spacing_m > 0):
        raise PlanningError(f"spacing must be > 0, got {spacing_m}")
    if margin_m < 0:
        raise PlanningError(f"margin must be >= 0, got {margin_m}")
    poly = _polygon(area, frame)
    if margin_m > 0:
        poly = _largest(poly.buffer(-margin_m))
        if poly.is_empty:
            raise PlanningError(f"area vanishes with a {margin_m} m margin")
    start_en = frame.to_en(start) if start is not None else EN(0.0, 0.0)

    angle = _long_axis_deg(poly)
    rot = affinity.rotate(poly, -angle, origin=(0, 0))  # lanes run along x in the rotated frame
    routes = []
    for vehicle, strip in zip(vehicles, _equal_area_strips(rot, len(vehicles)), strict=True):
        lanes = _lanes(strip, spacing_m)
        if not lanes:
            raise PlanningError(f"strip for {vehicle} has no lanes; use fewer drones or a smaller spacing")
        pts = _boustrophedon(lanes, affinity.rotate(Point(start_en.e, start_en.n), -angle, origin=(0, 0)))
        en_pts = [affinity.rotate(Point(x, y), angle, origin=(0, 0)) for x, y in pts]
        wps = tuple(Waypoint(frame.to_latlon(EN(p.x, p.y)), alt_rel_m) for p in en_pts)
        routes.append(Route(vehicle, wps, on_end, "coverage"))
    return routes


def _polygon(area: Sequence[LatLon], frame: LocalFrame) -> Polygon:
    if len(area) < 3:
        raise PlanningError(f"area needs at least 3 vertices, got {len(area)}")
    en = [frame.to_en(p) for p in area]
    poly = Polygon([(p.e, p.n) for p in en])
    if not poly.is_valid or poly.area <= 0:
        raise PlanningError("area polygon is self-intersecting or empty")
    return poly


def _largest(g: BaseGeometry) -> Polygon:
    """The biggest polygon of a (multi)polygon result; empty Polygon if none."""
    if isinstance(g, Polygon):
        return g
    polys = [p for p in getattr(g, "geoms", []) if isinstance(p, Polygon)]
    return max(polys, key=lambda p: p.area) if polys else Polygon()


def _long_axis_deg(poly: Polygon) -> float:
    """Direction of the longest edge of the minimum rotated rectangle, degrees from east."""
    rect = poly.minimum_rotated_rectangle
    xs, ys = rect.exterior.coords.xy
    edges = [(xs[i + 1] - xs[i], ys[i + 1] - ys[i]) for i in range(2)]
    dx, dy = max(edges, key=lambda d: math.hypot(*d))
    return math.degrees(math.atan2(dy, dx))


def _equal_area_strips(poly: Polygon, n: int) -> list[Polygon]:
    """Cut ``poly`` with horizontal lines into ``n`` pieces of equal area (bottom to top)."""
    minx, miny, maxx, maxy = poly.bounds
    cuts = [miny]
    for k in range(1, n):
        target = poly.area * k / n
        lo, hi = cuts[-1], maxy
        for _ in range(_BISECT_STEPS):
            mid = (lo + hi) / 2
            if poly.intersection(box(minx - 1, miny - 1, maxx + 1, mid)).area < target:
                lo = mid
            else:
                hi = mid
        cuts.append((lo + hi) / 2)
    cuts.append(maxy)
    return [_largest(poly.intersection(box(minx - 1, a, maxx + 1, b))) for a, b in pairwise(cuts)]


def _lanes(strip: Polygon, spacing_m: float) -> list[tuple[float, float, float]]:
    """Horizontal lanes (y, x_from, x_to), bottom to top, evenly spaced and at most ``spacing_m`` apart.

    Each lane is the longest piece of the line inside the strip; on a non-convex strip a lane can therefore
    miss a side pocket.
    """
    if strip.is_empty:
        return []
    minx, miny, maxx, maxy = strip.bounds
    n = max(1, math.ceil((maxy - miny) / spacing_m - 1e-9))
    step = (maxy - miny) / n
    lanes = []
    for k in range(n):
        y = miny + step * (k + 0.5)
        cut = strip.intersection(LineString([(minx - 1, y), (maxx + 1, y)]))
        segs = list(cut.geoms) if isinstance(cut, MultiLineString) else [cut] if isinstance(cut, LineString) else []
        segs = [s for s in segs if s.length > 0]
        if not segs:
            continue
        xs = max(segs, key=lambda s: s.length).coords.xy[0]
        lanes.append((y, min(xs), max(xs)))
    return lanes


def _boustrophedon(lanes: list[tuple[float, float, float]], start: Point) -> list[tuple[float, float]]:
    """Order lane ends so the route starts at the lane end nearest ``start`` and alternates direction."""
    corners = [(0, False), (0, True), (len(lanes) - 1, False), (len(lanes) - 1, True)]

    def corner_xy(i: int, right: bool) -> tuple[float, float]:
        y, x0, x1 = lanes[i]
        return (x1 if right else x0, y)

    first, right = min(corners, key=lambda c: Point(corner_xy(*c)).distance(start))
    order = lanes if first == 0 else lanes[::-1]
    pts: list[tuple[float, float]] = []
    for y, x0, x1 in order:
        a, b = ((x1, y), (x0, y)) if right else ((x0, y), (x1, y))
        pts += [a, b]
        right = not right
    return pts
