"""rs_mission entry point: python -m rs_mission --config config [--core 127.0.0.1:50051]."""

from __future__ import annotations

import argparse
import logging
import signal
import sys
import threading
from pathlib import Path

import grpc
from rs_common.config import ConfigError, load_fleet, load_mission, load_policy
from rs_common.geo import LatLon, LocalFrame
from rs_common.logs import setup_logging
from rsctl.client import CommandRejected, Gcs
from shapely.geometry import Polygon

from .planner import MissionPlanner
from .runner import DispatchRefused, Runner

logger = logging.getLogger("rs_mission")


class _GcsCore:
    """rsctl.Gcs adapted to the runner's CoreApi (typed refusals)."""

    def __init__(self, g: Gcs) -> None:
        self.g = g

    def board(self):
        return self.g.board()

    def vehicles(self):
        return self.g.vehicles()

    def telemetry(self):
        return self.g.telemetry()

    def upsert_target(self, t):
        try:
            return self.g.upsert_target(t)
        except CommandRejected as err:
            logger.warning("target not stored", extra={"target_id": t.id, "error": str(err)})
            return None

    def dispatch(self, v: str, lat: float, lon: float, target_id: int = 0, drop_alt_m: float = 0,
                 expiry_s: int = 0) -> int:
        try:
            return self.g.dispatch(v, lat, lon, target_id, drop_alt_m, expiry_s)
        except CommandRejected as err:
            raise DispatchRefused(str(err)) from err


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="rs_mission", description=__doc__)
    p.add_argument("--config", type=Path, default=Path("config"))
    p.add_argument("--core", default="127.0.0.1:50051", help="rs_core gRPC address")
    p.add_argument("--period", type=float, default=1.0, help="seconds between decisions")
    p.add_argument("--log-dir", type=Path, default=None, help="write mission.jsonl here")
    p.add_argument("--log-level", default="INFO")
    args = p.parse_args(argv)
    setup_logging("mission", args.log_dir / "mission.jsonl" if args.log_dir else None, args.log_level)
    try:
        fleet, policy, mission = load_fleet(args.config), load_policy(args.config), load_mission(args.config)
    except ConfigError as err:
        print(f"configuration invalid: {err}", file=sys.stderr)
        return 2
    frame = LocalFrame(LatLon(fleet.mission_origin.lat, fleet.mission_origin.lon))
    boundary = Polygon([(e.e, e.n) for e in (frame.to_en(LatLon(q.lat, q.lon)) for q in policy.geofence.polygon)])
    g = Gcs(args.core, actor="rs_mission", confirmed=True)
    runner = Runner(_GcsCore(g), MissionPlanner(mission, frame, boundary))
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    started = False
    while not stop.is_set():
        try:
            if not started:
                g.wait_ready(5.0)
                runner.start()
                started = True
                logger.info("connected to rs_core", extra={"core": args.core})
            runner.step()
        except (grpc.RpcError, grpc.FutureTimeoutError) as err:
            logger.warning("rs_core unreachable; retrying", extra={"core": args.core, "error": str(err)})
        stop.wait(args.period)
    g.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
