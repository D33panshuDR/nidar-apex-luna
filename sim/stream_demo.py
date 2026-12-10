"""Stream a test video as every drone in fleet.yaml, to view in the GCS Streams tab without drones.

    pixi run fetch-test-video          # once: downloads sim/media/test.mp4 (about 2 MB)
    pixi run stream-demo               # every drone, test video, to 127.0.0.1
    pixi run stream-demo --only S1,D1 --source test --host 192.168.1.10

Each stream is ``python -m rs_air.stream`` (the code a drone runs), with the callsign and time burnt into the
picture so you can check that every tile shows the right drone. Ctrl-C stops them all.
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
VIDEO = ROOT / "sim" / "media" / "test.mp4"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=ROOT / "config")
    ap.add_argument("--only", default="", help="comma-separated callsigns (default: every drone in fleet.yaml)")
    ap.add_argument("--source", choices=["file", "test"], default="file", help="file = sim/media/test.mp4")
    ap.add_argument("--host", default="127.0.0.1", help="GCS address")
    args = ap.parse_args(argv)
    if args.source == "file" and not VIDEO.is_file():
        print(f"{VIDEO.relative_to(ROOT)} is missing: run `pixi run fetch-test-video` first, or use --source test",
              file=sys.stderr)
        return 2
    with (args.config / "fleet.yaml").open() as f:
        fleet = [v["callsign"] for v in yaml.safe_load(f)["vehicles"]]
    wanted = [c for c in args.only.split(",") if c] or fleet
    unknown = sorted(set(wanted) - set(fleet))
    if unknown:
        print(f"not in fleet.yaml: {', '.join(unknown)}", file=sys.stderr)
        return 2
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(str(ROOT / p) for p in ("py", "shared/py", "uav"))}
    procs = []
    for callsign in wanted:
        cmd = [sys.executable, "-m", "rs_air.stream", "--callsign", callsign, "--config", str(args.config),
               "--source", args.source, "--host", args.host, "--label", callsign]
        if args.source == "file":
            cmd += ["--file", str(VIDEO)]
        procs.append(subprocess.Popen(cmd, env=env))
    print(f"streaming {', '.join(wanted)} to {args.host}; open the Streams tab. Ctrl-C to stop.")
    stop = False

    def _stop(*_: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    while not stop and all(p.poll() is None for p in procs):
        time.sleep(0.5)
    for p in procs:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
    for p in procs:
        p.wait()
    return 0


if __name__ == "__main__":
    sys.exit(main())
