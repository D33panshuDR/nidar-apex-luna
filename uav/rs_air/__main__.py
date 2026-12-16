"""rs_air entry point.

    python -m rs_air --callsign D1 --fc tcp:127.0.0.1:5762 --gcs 127.0.0.1:14561     # bridge (SITL)
    python -m rs_air --callsign D1 --fc udpin:127.0.0.1:14560                         # behind mavlink-router

Role, sysid and kit slots come from ``config/fleet.yaml``; tuning from ``config/air.yaml``.
Logs go to ``<log-dir>/air-<callsign>.jsonl``; crash-safe state to ``<state-dir>/<callsign>/``.
"""

from __future__ import annotations

import argparse
import logging
import os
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
from .geotag.survey import make_frame_source
from .link import BridgeLink, GcsLink, RouterLink
from .lora.frames import LoraError, parse_key
from .lora.node import LoraNode
from .lora.radio import Radio, open_radio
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


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    setup_logging("rs_air", args.log_dir / f"air-{args.callsign}.jsonl", args.log_level)
    try:
        fleet = load_fleet(args.config)
        vehicle = fleet.by_callsign(args.callsign)
        cfg = load_air(args.air_config or args.config)
        gcs = _split_hostport(args.gcs) if args.gcs else None
        stream_host = cfg.stream.host or (gcs[0] if gcs else "")
        if cfg.stream.enabled and not stream_host:
            raise ConfigError("stream.enabled needs stream.host (the GCS address) in router mode")
    except ConfigError as err:
        logger.error("configuration error", extra={"error": str(err)})
        return 2
    radio: Radio | None = None
    lora: LoraNode | None = None
    if cfg.lora.enabled:
        try:
            key = parse_key(os.environ.get(cfg.lora.key_env, ""))
            radio = open_radio(cfg.lora.device, vehicle.sysid, dict(cfg.lora.module))
        except LoraError as err:
            logger.error("LoRa backup link unavailable", extra={"error": str(err), "device": cfg.lora.device,
                                                                 "key_env": cfg.lora.key_env})
            return 2
    origin = fleet.mission_origin.latlon()
    frame = LocalFrame(origin)
    ours = fleet.gcs.sysid
    fci = MavlinkFci(args.fc, vehicle.sysid, origin, gcs_sysid=ours)
    link: GcsLink = BridgeLink(fci, gcs[0], gcs[1], vehicle.sysid, gcs_sysid=ours) if gcs else RouterLink(fci, gcs_sysid=ours)
    if radio is not None:
        lora = LoraNode(vehicle.sysid, fleet.lora_slot(vehicle), key, radio, fci, cfg.lora.beacon_timeout_s)
        logger.info("LoRa backup link on", extra={"device": cfg.lora.device, "slot": lora.slot})
    store = StateStore(args.state_dir / vehicle.callsign)
    agent = Agent(vehicle, cfg, frame, fci, link, store, time.monotonic, time.time,
                  frame_source=make_frame_source(cfg, frame, time.monotonic) if vehicle.role == "scout" else None,
                  hardware=make_delivery_hardware(cfg.delivery, vehicle.kits, fci) if vehicle.role == "delivery" else None,
                  # A GCS on this host means simulation: this computer's Wi-Fi says nothing about the drone.
                  wifi_dbm=None if gcs and gcs[0] in ("127.0.0.1", "localhost") else read_wifi_dbm, lora=lora)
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
    try:
        while not stop:
            t0 = time.monotonic()
            agent.tick()
            if streamer is not None:
                streamer.tick(t0)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except Exception:
        logger.exception("rs_air crashed")
        return 1
    finally:
        if streamer is not None:
            streamer.stop()
        if radio is not None:
            radio.close()
    logger.info("stopped")
    return 0


if __name__ == "__main__":
    sys.exit(main())
