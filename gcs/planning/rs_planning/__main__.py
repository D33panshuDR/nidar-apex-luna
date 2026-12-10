"""rs_planning CLI: plan routes, print them, and optionally send them to rs_core.

    python -m rs_planning coverage --vehicles S1,S2 --spacing 20                 # plan and print only
    python -m rs_planning coverage --vehicles S1,S2 --spacing 20 --send -y       # fly it
    python -m rs_planning coverage --vehicles S1 --margin 40 --json              # waypoints as JSON on stdout

The area defaults to the geofence polygon in <config>/policy.yaml; pass --area LAT,LON (three or more times)
to plan over another polygon. Drones must already be airborne in GUIDED when the routes are sent.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

import grpc
from rs_common.config import ConfigError, load_fleet, load_policy
from rs_common.geo import LatLon, LocalFrame
from rs_common.logs import setup_logging
from rsctl.client import CommandRejected, Gcs

from .coverage import plan_coverage
from .route import PlanningError, Route, RouteEnd
from .send import send_routes

logger = logging.getLogger("rs_planning")


def _latlon(s: str) -> LatLon:
    try:
        lat, lon = (float(x) for x in s.split(","))
        return LatLon(lat, lon)
    except ValueError:
        raise argparse.ArgumentTypeError(f"expected LAT,LON, got {s!r}") from None


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="rs_planning", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", type=Path, default=Path("config"))
    p.add_argument("--core", default="127.0.0.1:50051", help="rs_core gRPC address (with --send)")
    p.add_argument("--log-level", default="info")
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("coverage", help="lawnmower coverage of an area, one strip per drone")
    c.add_argument("--vehicles", required=True, help="comma list, e.g. S1,S2")
    c.add_argument("--spacing", type=float, default=20.0, help="max distance between lanes, m")
    c.add_argument("--alt", type=float, default=0.0, help="m above home; 0 = each drone's band")
    c.add_argument("--margin", type=float, default=5.0, help="keep this far inside the area, m")
    c.add_argument("--area", type=_latlon, action="append", metavar="LAT,LON", help="polygon vertex (repeat, >= 3)")
    c.add_argument("--end", choices=[e.value for e in RouteEnd], default=RouteEnd.RTL.value)
    c.add_argument("--json", action="store_true", help="print the routes as JSON")
    c.add_argument("--send", action="store_true", help="start the routes on rs_core")
    c.add_argument("-y", "--yes", action="store_true", help="confirm the intervention (competition profile)")
    return p


def _print(routes: list[Route], as_json: bool) -> None:
    if as_json:
        print(json.dumps([{"vehicle": r.vehicle, "on_end": r.on_end.value, "source": r.source,
                           "waypoints": [{"lat": w.pos.lat, "lon": w.pos.lon, "alt_rel_m": w.alt_rel_m,
                                          "hold_s": w.hold_s} for w in r.waypoints]} for r in routes], indent=2))
        return
    for r in routes:
        print(f"{r.vehicle:<4} {len(r.waypoints):>3} waypoints {r.length_m():7.0f} m  then {r.on_end.value}")


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    setup_logging("rs_planning", None, args.log_level)
    try:
        fleet = load_fleet(args.config)
        area = args.area or [g.latlon() for g in load_policy(args.config).geofence.polygon]
        origin = fleet.mission_origin.latlon()
        routes = plan_coverage(area, [v for v in args.vehicles.split(",") if v], args.spacing, LocalFrame(origin),
                               start=origin, alt_rel_m=args.alt, margin_m=args.margin, on_end=RouteEnd(args.end))
    except (ConfigError, PlanningError) as err:
        print(f"cannot plan: {err}", file=sys.stderr)
        return 2
    _print(routes, args.json)
    if not args.send:
        return 0
    g = Gcs(args.core, actor="rs_planning", confirmed=args.yes)
    try:
        ids = send_routes(g, routes)
    except CommandRejected as err:
        print(f"rejected: {err}", file=sys.stderr)
        return 3
    except grpc.RpcError as err:
        print(f"rs_core unreachable at {args.core}: {err.code().name}", file=sys.stderr)
        return 5
    finally:
        g.close()
    for vehicle, rid in ids.items():
        print(f"{vehicle}: route {rid}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
