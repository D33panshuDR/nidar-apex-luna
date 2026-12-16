"""rs_air entry point.

    python -m rs_air --callsign D1 --fc tcp:127.0.0.1:5762 --gcs 127.0.0.1:14561     # bridge (SITL)
    python -m rs_air --callsign D1 --fc udpin:127.0.0.1:14560                         # behind mavlink-router
    python -m rs_air --callsign S1 --fc /dev/ttyTHS1 --fc-baud 921600 --gcs 10.0.0.1:14551   # bridge on a UART

Role, sysid and kit slots come from ``config/fleet.yaml``; tuning from ``config/air.yaml``.
Logs go to ``<log-dir>/air-<callsign>.jsonl``; crash-safe state to ``<state-dir>/<callsign>/``.
"""

from __future__ import annotations

import argparse
import logging
import signal
import sys
import time
from pathlib import Path

from rs_common.config import ConfigError, load_air, load_fleet
from rs_common.geo import LocalFrame
from rs_common.logs import setup_logging

from .agent import Agent
from .delivery.hardware import make_delivery_hardware
from .fc.mavlink import MavlinkFci
from .geotag.pipeline_supervisor import PipelineSupervisor, pipeline_command, popen_pipeline_spawner
from .geotag.survey import make_frame_source
from .link import BridgeLink, GcsLink, RouterLink
from .store import StateStore
from .stream.pipeline import build_commands, stream_port
from .stream.streamer import Streamer, popen_spawner
from .wifi import read_wifi_dbm

logger = logging.getLogger("rs_air")
ROOT = Path(__file__).resolve().parents[2]


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="rs_air", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--callsign", required=True)
    ap.add_argument("--fc", required=True, help="pymavlink URL of the flight controller (tcp:, udpin:, /dev/tty...)")
    ap.add_argument("--no-supervise-pipeline", action="store_true",
                    help="do not start/stop nidar_pipeline on the GCS command: it is started by hand (uav/edge/run_scout.sh)")
    ap.add_argument("--fc-baud", type=int, default=115200, help="baud rate when --fc is a serial device")
    ap.add_argument("--gcs", default="", help="host:port of rs_core for this vehicle (bridge mode); empty = router mode")
    ap.add_argument("--config", type=Path, default=ROOT / "config")
    ap.add_argument("--air-config", type=Path, default=None, help="directory holding air.yaml (default: --config)")
    ap.add_argument("--state-dir", type=Path, default=ROOT / "runs" / "air-state")
    ap.add_argument("--log-dir", type=Path, default=ROOT / "runs" / "air-logs")
    ap.add_argument("--log-level", default="info")
    return ap.parse_args(argv)


def _split_hostport(s: str) -> tuple[str, int]:
    host, _, port = s.rpartition(":")
    if not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ConfigError(f"--gcs must be host:port, got {s!r}")
    return host, int(port)


MAX_FAILED_TICKS = 100   # 5 s at the default 20 Hz


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    setup_logging("rs_air", args.log_dir / f"air-{args.callsign}.jsonl", args.log_level)
    try:
        fleet = load_fleet(args.config)
        vehicle = fleet.by_callsign(args.callsign)
        cfg = load_air(args.air_config or args.config)
        if args.no_supervise_pipeline:
            cfg = cfg.model_copy(update={"survey": cfg.survey.model_copy(update={"supervise_pipeline": False})})
        gcs = _split_hostport(args.gcs) if args.gcs else None
        stream_host = cfg.stream.host or (gcs[0] if gcs else "")
        if cfg.stream.enabled and not stream_host:
            raise ConfigError("stream.enabled needs stream.host (the GCS address) in router mode")
    except ConfigError as err:
        logger.error("configuration error", extra={"error": str(err)})
        return 2
    origin = fleet.mission_origin.latlon()
    frame = LocalFrame(origin)
    ours = fleet.gcs.sysid
    fci = MavlinkFci(args.fc, vehicle.sysid, origin, gcs_sysid=ours, baud=args.fc_baud)
    link: GcsLink = BridgeLink(fci, gcs[0], gcs[1], vehicle.sysid, gcs_sysid=ours) if gcs else RouterLink(fci, gcs_sysid=ours)
    store = StateStore(args.state_dir / vehicle.callsign)
    source = make_frame_source(cfg, frame, time.monotonic) if vehicle.role == "scout" else None
    supervisor: PipelineSupervisor | None = None
    if vehicle.role == "scout" and cfg.survey.supervise_pipeline:
        if cfg.stream.enabled:
            logger.error("configuration error", extra={"error": "survey.supervise_pipeline owns the camera and sends its own "
                                                                 "video: set stream.enabled to false in air.yaml"})
            return 2
        if not stream_host and cfg.survey.pipeline_stream:
            logger.error("configuration error", extra={"error": "survey.pipeline_stream needs the GCS address: use --gcs "
                                                                 "or stream.host in router mode"})
            return 2
        cmd, env = pipeline_command(cfg.survey, ROOT, f"{stream_host}:{stream_port(cfg.stream, vehicle.sysid)}" if stream_host else "")
        supervisor = PipelineSupervisor(popen_pipeline_spawner(cmd, ROOT, env, args.log_dir / f"pipeline-{args.callsign}.log"),
                                      alive=lambda: bool(getattr(source, "alive", True)))
    agent = Agent(vehicle, cfg, frame, fci, link, store, time.monotonic, time.time,
                  frame_source=source,
                  hardware=make_delivery_hardware(cfg.delivery, vehicle.kits, fci) if vehicle.role == "delivery" else None,
                  # A GCS on this host means simulation: this computer's Wi-Fi says nothing about the drone.
                  wifi_dbm=None if gcs and gcs[0] in ("127.0.0.1", "localhost") else read_wifi_dbm,
                  survey_supervisor=supervisor)
    streamer: Streamer | None = None
    if cfg.stream.enabled:
        port = stream_port(cfg.stream, vehicle.sysid)
        streamer = Streamer(build_commands(cfg.stream, stream_host, port),
                            popen_spawner(args.log_dir / f"stream-{args.callsign}.ffmpeg.log"), f"{stream_host}:{port}")
    stop = False

    def _stop(*_: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    period = 1.0 / cfg.tick_hz
    logger.info("running", extra={"fc": args.fc, "gcs": args.gcs or "router", "tick_hz": cfg.tick_hz})
    failures = 0   # consecutive ticks that raised
    try:
        while not stop:
            t0 = time.monotonic()
            try:
                agent.tick()
                if streamer is not None:
                    streamer.tick(t0)
                failures = 0
            except Exception:
                # One bad tick (a malformed message, a transient FC error) must not end detection in the air: log it
                # and carry on. A fault that repeats for MAX_FAILED_TICKS in a row is not transient: exit non-zero.
                failures += 1
                logger.exception("tick failed", extra={"consecutive": failures})
                if failures >= MAX_FAILED_TICKS:
                    logger.error("rs_air gives up: ticks keep failing")
                    return 1
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    finally:
        if supervisor is not None:
            supervisor.close()
        if streamer is not None:
            streamer.stop()
    logger.info("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
