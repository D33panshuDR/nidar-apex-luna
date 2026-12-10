"""Hand planned routes to rs_core. All or nothing: if one drone refuses its route, the others are cancelled."""
from __future__ import annotations

import logging
from collections.abc import Iterable, Sequence
from typing import Protocol

from rs.v1 import routes_pb2

from .route import Route

logger = logging.getLogger(__name__)


class RouteApi(Protocol):
    """The part of :class:`rsctl.client.Gcs` this module uses (a fake in tests)."""

    def follow_route(self, v: str, waypoints: Iterable[routes_pb2.Waypoint], on_end: str = "hold",
                     acceptance_m: float = 0, leg_timeout_s: float = 0, source: str = "") -> int: ...

    def cancel_route(self, route_id: int) -> object: ...


def to_proto(route: Route) -> list[routes_pb2.Waypoint]:
    """The route's waypoints as rs.v1 protobufs."""
    return [routes_pb2.Waypoint(lat_deg=w.pos.lat, lon_deg=w.pos.lon, alt_rel_m=w.alt_rel_m, hold_s=w.hold_s)
            for w in route.waypoints]


def send_routes(core: RouteApi, routes: Sequence[Route], acceptance_m: float = 0,
                leg_timeout_s: float = 0) -> dict[str, int]:
    """Start every route; returns ``{vehicle: route_id}``.

    Raises:
        Whatever ``core.follow_route`` raises (``rsctl.client.CommandRejected`` from rs_core). Routes already
        started in this call are cancelled first, so a partial plan never flies.
    """
    started: dict[str, int] = {}
    try:
        for r in routes:
            started[r.vehicle] = core.follow_route(r.vehicle, to_proto(r), r.on_end.value, acceptance_m,
                                                   leg_timeout_s, r.source)
            logger.info("route started", extra={"vehicle": r.vehicle, "route_id": started[r.vehicle],
                                                "waypoints": len(r.waypoints)})
    except Exception:
        for vehicle, rid in started.items():
            logger.warning("cancelling route after a failed send", extra={"vehicle": vehicle, "route_id": rid})
            core.cancel_route(rid)
        raise
    return started
