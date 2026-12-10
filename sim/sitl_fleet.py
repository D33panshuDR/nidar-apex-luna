"""Launch one ArduCopter SITL per vehicle in config/fleet.yaml, each talking MAVLink over UDP to rs_core.

    pixi run sitl-fleet                 # all 7 vehicles
    pixi run sitl-fleet --only S1,D1    # a subset

Each vehicle: SITL instance i, its own workdir (eeprom, logs), home = its pad cell, boot params from boot.parm.
SERIAL0 is either
  * udpclient:127.0.0.1:<udp_port>, straight to the port rs_core binds for that vehicle (default), or
  * --via-air: SITL's own tcp:<5760+10i>, for an rs_air companion (`rs_air --fc tcp:... --gcs ...`) that bridges
    FC <-> GCS like mavlink-router does on the real drone. The launcher writes <workdir>/fleet.json with the URLs.
Runs in real time until Ctrl+C; a SITL that dies is reported loudly (not restarted silently).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
EARTH_R = 6378137.0


def find_ardupilot(explicit: str | None) -> Path:
    for c in (explicit, os.environ.get("RS_ARDUPILOT"), Path.home() / "ardupilot_src"):
        if c and (Path(c) / "build/sitl/bin/arducopter").exists():
            return Path(c)
    sys.exit("ArduCopter SITL not found: set RS_ARDUPILOT to an ArduPilot tree with build/sitl/bin/arducopter")


def offset(lat: float, lon: float, east_m: float, north_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


@dataclass
class Vehicle:
    callsign: str
    sysid: int
    udp_port: int
    band_m: float
    home: tuple[float, float]
    kits: list[dict]


def load_fleet(config: Path) -> tuple[list[Vehicle], float]:
    f = yaml.safe_load((config / "fleet.yaml").read_text())
    pc = f["pad"]["center"]
    cell = float(f["pad"]["cell_m"])
    alt = float(f["mission_origin"]["alt_amsl_m"])
    out = []
    for v in f["vehicles"]:
        row, col = v["pad_cell"]
        out.append(Vehicle(v["callsign"], int(v["sysid"]), int(v["udp_port"]), float(v["band_m"]),
                           offset(pc["lat"], pc["lon"], (col - 1) * cell, (1 - row) * cell), v.get("kits", [])))
    return out, alt


def boot_params(v: Vehicle) -> dict[str, float]:
    p = {
        "SYSID_THISMAV": v.sysid,
        "FS_GCS_ENABLE": 1,          # GCS heartbeat lost -> RTL (the GCS's link failsafe is on board)
        "FS_GCS_TIMEOUT": 5,
        # ArduPilot 4.7+ names (metres, m/s). Unknown names are ignored silently by the FC, so the G1 demo
        # reads RTL_ALT_M back before flying.
        "RTL_ALT_M": v.band_m,       # return in its own altitude band
        "RTL_LOIT_TIME": 0,
        "BATT_CAPACITY": 10000,
        "WP_SPD": 5,
    }
    for k in v.kits:  # drop servos: plain PWM outputs driven by DO_SET_SERVO
        p[f"SERVO{k['servo_channel']}_FUNCTION"] = 0
        p[f"SERVO{k['servo_channel']}_MIN"] = 800
        p[f"SERVO{k['servo_channel']}_MAX"] = 2200
        p[f"SERVO{k['servo_channel']}_TRIM"] = k.get("locked_pwm", 1100)
    return p


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(ROOT / "config"))
    ap.add_argument("--only", default="", help="comma-separated callsigns")
    ap.add_argument("--ardupilot", default=None)
    ap.add_argument("--workdir", default=str(ROOT / "sim_runs" / time.strftime("%Y%m%d-%H%M%S")))
    ap.add_argument("--speedup", type=float, default=1.0)
    ap.add_argument("--gcs-host", default="127.0.0.1")
    ap.add_argument("--via-air", action="store_true", help="leave SERIAL0 on TCP for an rs_air bridge per vehicle")
    args = ap.parse_args()

    ardu = find_ardupilot(args.ardupilot)
    binary = ardu / "build/sitl/bin/arducopter"
    copter_parm = ardu / "Tools/autotest/default_params/copter.parm"
    fleet, alt = load_fleet(Path(args.config))
    if args.only:
        want = {c.strip().upper() for c in args.only.split(",")}
        fleet = [v for v in fleet if v.callsign.upper() in want]
        if not fleet:
            sys.exit(f"--only matched no vehicles: {args.only}")

    root = Path(args.workdir)
    procs: list[tuple[Vehicle, subprocess.Popen, Path]] = []
    manifest = []
    for i, v in enumerate(fleet):
        wd = root / v.callsign
        wd.mkdir(parents=True, exist_ok=True)
        boot = wd / "boot.parm"
        boot.write_text("".join(f"{k} {val:g}\n" for k, val in boot_params(v).items()))
        cmd = [str(binary), "--model", "+", "--speedup", f"{args.speedup:g}", "-I", str(i), "--wipe",
               "--home", f"{v.home[0]:.8f},{v.home[1]:.8f},{alt:.1f},0", "--sysid", str(v.sysid),
               "--defaults", f"{copter_parm},{boot}"]
        fc_url = f"tcp:127.0.0.1:{5760 + 10 * i}"
        if not args.via_air:
            cmd += ["--serial0", f"udpclient:{args.gcs_host}:{v.udp_port}"]
        logf = open(wd / "sitl.log", "w")  # noqa: SIM115 - lives as long as the process
        p = subprocess.Popen(cmd, cwd=wd, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append((v, p, wd))
        link = f"fc {fc_url} (rs_air bridges to udp {args.gcs_host}:{v.udp_port})" if args.via_air \
            else f"udp {args.gcs_host}:{v.udp_port}"
        manifest.append({"callsign": v.callsign, "sysid": v.sysid, "fc": fc_url, "gcs": f"{args.gcs_host}:{v.udp_port}",
                         "via_air": args.via_air, "pid": p.pid, "workdir": str(wd)})
        print(f"{v.callsign:<3} sysid {v.sysid:<3} -> {link}  home {v.home[0]:.7f},{v.home[1]:.7f}  pid {p.pid}  {wd}")
    (root / "fleet.json").write_text(json.dumps(manifest, indent=2))

    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"{len(procs)} SITL instances running (real time x{args.speedup:g}); Ctrl+C to stop")
    dead: set[str] = set()
    while not stopping:
        for v, p, wd in procs:
            if p.poll() is not None and v.callsign not in dead:
                dead.add(v.callsign)
                print(f"!!! {v.callsign} SITL exited with {p.returncode}; see {wd / 'sitl.log'}", file=sys.stderr)
        if len(dead) == len(procs):
            break
        time.sleep(0.5)
    for _, p, _ in procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGTERM)
    for _, p, _ in procs:
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    print("SITL fleet stopped")
    return 1 if dead else 0


if __name__ == "__main__":
    sys.exit(main())
