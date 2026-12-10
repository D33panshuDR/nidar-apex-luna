"""Run only the video stream of one drone (bench tests, demos), without a flight controller.

    python -m rs_air.stream --callsign S1                       # air.yaml stream settings, test pattern
    python -m rs_air.stream --callsign S1 --source file --file sim/media/test.mp4 --host 127.0.0.1 --label S1

On a drone, ``rs_air`` starts the same stream itself when ``stream.enabled`` is true.
"""

from __future__ import annotations

import argparse
import logging
import signal
import sys
import time
from pathlib import Path

from rs_common.config import ConfigError, load_air, load_fleet
from rs_common.logs import setup_logging

from .pipeline import build_commands, stream_port
from .streamer import Streamer, popen_spawner

logger = logging.getLogger("rs_air.stream")
ROOT = Path(__file__).resolve().parents[3]


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="rs_air.stream", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--callsign", required=True)
    ap.add_argument("--config", type=Path, default=ROOT / "config", help="directory holding fleet.yaml")
    ap.add_argument("--air-config", type=Path, default=None, help="directory holding air.yaml (default: --config)")
    ap.add_argument("--source", choices=["test", "file", "v4l2", "rpicam"], help="override stream.source")
    ap.add_argument("--file", help="override stream.file")
    ap.add_argument("--host", help="GCS address (overrides stream.host)")
    ap.add_argument("--label", default="", help="text burnt into the picture, with the time")
    ap.add_argument("--log-dir", type=Path, default=ROOT / "runs" / "air-logs")
    ap.add_argument("--log-level", default="info")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    setup_logging("rs_air.stream", args.log_dir / f"stream-{args.callsign}.jsonl", args.log_level)
    try:
        vehicle = load_fleet(args.config).by_callsign(args.callsign)
        cfg = load_air(args.air_config or args.config).stream
        overrides = {k: v for k, v in (("source", args.source), ("file", args.file), ("host", args.host)) if v}
        cfg = cfg.model_validate({**cfg.model_dump(), **overrides})
    except (ConfigError, ValueError) as err:
        logger.error("configuration error", extra={"error": str(err)})
        return 2
    host = cfg.host or "127.0.0.1"
    port = stream_port(cfg, vehicle.sysid)
    streamer = Streamer(build_commands(cfg, host, port, args.label),
                        popen_spawner(args.log_dir / f"stream-{args.callsign}.ffmpeg.log"), f"{host}:{port}")
    stop = False

    def _stop(*_: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    logger.info("streaming", extra={"callsign": vehicle.callsign, "to": f"{host}:{port}", "source": cfg.source})
    while not stop:
        streamer.tick(time.monotonic())
        time.sleep(0.2)
    streamer.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
