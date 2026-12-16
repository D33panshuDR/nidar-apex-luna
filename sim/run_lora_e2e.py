"""LoRa backup link end to end: the IP link of a flying drone goes down, the GCS keeps control over LoRa.

    pixi run lora-e2e                                  # SITL drone D1, simulated air on localhost UDP
    pixi run lora-e2e --gcs-lora /dev/ttyUSB0 --air-lora /dev/ttyUSB1   # the same over two real modules

Starts, in one run directory (runs/lora-e2e-<time>/): rs_core with LoRa enabled, one ArduCopter SITL, and its
rs_air bridge with LoRa enabled. The link key is a fresh random one, given to both through RS_LORA_KEY.

Scenario 1, IP down: take off, black out the drone's IP link at the GCS (both directions). Checks that the GCS
reports LORA_ONLY, keeps getting heartbeats and position, that the drone stays in GUIDED (rs_air relays the GCS
heartbeat, so FS_GCS does not fire), and that RTL sent from the GCS reaches the drone over LoRa and is acknowledged.
The drone lands and disarms while the GCS watches over LoRa.

Scenario 2, IP and LoRa down: take off again, black out both links (the GCS also stops its beacons). Without beacons
rs_air stops relaying, so the autopilot's own FS_GCS must take the drone home. Checked once the links come back.
"""
from __future__ import annotations

import argparse
import json
import os
import secrets
import shutil
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "py"), str(ROOT / "sim")]

from rsctl.client import Gcs
from run_e2e import CORE_BIN, E2EFailed, Stack, Timeline, wait_for

SIM_BASE_PORT = 47100
HOME_MODES = {"RTL", "LAND", "SMART_RTL"}


def lora_config(run: Path, gcs_device: str, air_device: str, module: str) -> tuple[Path, Path]:
    """Copies of config/ and sim/e2e/ with LoRa enabled on the given devices."""
    cfg = run / "config"
    shutil.copytree(ROOT / "config", cfg)
    policy = (cfg / "policy.yaml").read_text()
    for old, new in (("  enabled: false\n  device: /dev/ttyUSB0", f"  enabled: true\n  device: {gcs_device}"),
                     ("  module: {}", f"  module: {module}")):
        if old not in policy:
            raise E2EFailed(f"config/policy.yaml lora section changed; cannot find {old!r}")
        policy = policy.replace(old, new, 1)
    (cfg / "policy.yaml").write_text(policy)
    air = run / "air-config"
    air.mkdir()
    (air / "air.yaml").write_text((ROOT / "sim/e2e/air.yaml").read_text()
                                  + f"lora:\n  enabled: true\n  device: {air_device}\n  module: {module}\n")
    return cfg, air


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="D1")
    ap.add_argument("--gcs-lora", default=f"sim:{SIM_BASE_PORT}", help="GCS module serial port, or sim:<port>")
    ap.add_argument("--air-lora", default=f"sim:{SIM_BASE_PORT}", help="drone module serial port, or sim:<port>")
    ap.add_argument("--module", default="{}", help='tarang settings for both modules, e.g. \'{channel: "5"}\'')
    ap.add_argument("--only", choices=("ip-down", "all-down"), help="run one scenario")
    ap.add_argument("--keep", action="store_true", help="keep everything running after the checks")
    args = ap.parse_args()

    if not CORE_BIN.exists():
        sys.exit(f"{CORE_BIN} not found: run `pixi run build` first")
    run = ROOT / "runs" / time.strftime("lora-e2e-%Y%m%d-%H%M%S")
    run.mkdir(parents=True)
    print(f"run directory {run}")
    py = sys.executable
    pp = {"PYTHONPATH": os.pathsep.join(str(ROOT / p) for p in ("py", "shared/py", "uav", "gcs/mission"))}
    key = {"RS_LORA_KEY": secrets.token_hex(16)}  # never printed or written to the run directory
    stack = Stack(run)
    tl = Timeline()
    d = args.drone
    try:
        cfg, air = lora_config(run, args.gcs_lora, args.air_lora, args.module)
        stack.start("rs_core", [str(CORE_BIN), "--config", str(cfg), "--profile", "sitl", "--runs", str(run / "core"),
                                "--discovery-port", "0"], key)
        stack.start("sitl", [py, "sim/sitl_fleet.py", "--config", str(cfg), "--only", d, "--via-air",
                             "--workdir", str(run / "sitl")])
        manifest = run / "sitl" / "fleet.json"
        wait_for("SITL manifest", manifest.exists, 30, stack, 0.2)
        v = json.loads(manifest.read_text())[0]
        time.sleep(1.0)  # SITL opens its TCP port shortly after start
        stack.start(f"air-{d}", [py, "-m", "rs_air", "--callsign", d, "--fc", v["fc"], "--gcs", v["gcs"],
                                 "--config", str(cfg), "--air-config", str(air), "--state-dir", str(run / "air-state"),
                                 "--log-dir", str(run / "logs")], {**pp, **key})

        g = Gcs("127.0.0.1:50051", actor="lora-e2e", confirmed=True)
        wait_for("rs_core gRPC", lambda: bool(g.vehicles()), 30, stack)
        tl.mark("rs_core up")

        def tel():  # generated protobuf type, untyped
            return g.telemetry([d])[d]

        def lora_peer() -> dict:
            return g.dump().get("lora", {}).get("peers", {}).get(str(v["sysid"]), {})

        wait_for(f"{d} connected with GPS/EKF/home",
                 lambda: (t := tel()).connected and t.ekf_ok and t.gps_fix >= 3 and t.home_set, 180, stack, 2)
        tl.mark(f"{d} connected over IP")
        wait_for(f"LoRa frames from {d}", lambda: lora_peer().get("rx_frames", 0) > 3, 60, stack, 1)
        p = lora_peer()
        tl.mark(f"LoRa heard: {p['rx_frames']} frames, EUI {p['eui']}, RSSI {p.get('rssi_dbm')}")

        def take_off() -> None:
            g.takeoff(d, 20, wait=True, wait_s=60)
            wait_for(f"{d} at 15 m", lambda: tel().alt_rel_m > 15, 60, stack)
            tl.mark(f"{d} airborne in {tel().mode}")

        if args.only in (None, "ip-down"):
            print("\nScenario 1: IP link down, LoRa up")
            take_off()
            g.inject_fault(d, blackout=True, duration_s=600, transport="ip")
            tl.mark("IP link blacked out at the GCS (both directions)")
            wait_for("LORA_ONLY", lambda: tel().link_state == "LORA_ONLY", 20, stack, 0.5)
            tl.mark("GCS link state LORA_ONLY")
            hold_until = time.monotonic() + 25  # well past FS_GCS_TIMEOUT (5 s)
            while time.monotonic() < hold_until:
                stack.check_alive()
                t = tel()
                if t.mode in HOME_MODES:
                    raise E2EFailed(f"{d} switched to {t.mode} with LoRa up: FS_GCS fired, heartbeat relay failed")
                if not t.connected or t.link_state != "LORA_ONLY":
                    raise E2EFailed(f"{d} lost over LoRa: connected={t.connected} link={t.link_state}")
                time.sleep(1)
            t = tel()
            tl.mark(f"25 s on LoRa only: still {t.mode}, armed {t.armed}, alt {t.alt_rel_m:.1f} m, "
                    f"battery {t.battery_pct}%: FS_GCS held off by the relayed heartbeat")
            g.rtl(d, wait=True, wait_s=30)
            tl.mark("RTL sent over LoRa and acknowledged")
            wait_for(f"{d} in RTL", lambda: tel().mode == "RTL", 15, stack, 0.5)
            tl.mark(f"{d} reports RTL over LoRa")
            wait_for(f"{d} landed and disarmed", lambda: not tel().armed, 180, stack, 2)
            tl.mark(f"{d} disarmed at home (seen over LoRa)")
            g.clear_faults()
            wait_for("IP link back", lambda: tel().link_state in ("IP_HEALTHY", "IP_RECOVERING"), 30, stack, 1)
            tl.mark(f"faults cleared: {tel().link_state}")

        if args.only in (None, "all-down"):
            print("\nScenario 2: IP and LoRa down")
            wait_for("IP_HEALTHY", lambda: tel().link_state == "IP_HEALTHY", 30, stack, 1)
            take_off()
            g.inject_fault(d, blackout=True, duration_s=600, transport="all")
            tl.mark("IP and LoRa blacked out (GCS beacons stopped)")
            time.sleep(25)
            stack.check_alive()
            g.clear_faults()
            tl.mark("links restored after 25 s")
            wait_for(f"{d} heard again", lambda: tel().connected and tel().link_state != "NO_LINK", 30, stack, 1)
            t = tel()
            if t.armed and t.mode not in HOME_MODES:
                raise E2EFailed(f"{d} still {t.mode} after 25 s without any link: FS_GCS did not fire")
            tl.mark(f"{d} in {t.mode} (armed {t.armed}): the autopilot's FS_GCS took over")
            wait_for(f"{d} landed and disarmed", lambda: not tel().armed, 180, stack, 2)
            tl.mark(f"{d} disarmed")

        p = lora_peer()
        lora = g.dump().get("lora", {})
        print(f"\nLoRa: {lora.get('beacons')} beacons, {p.get('rx_frames')} frames from {d}, "
              f"{lora.get('rejected_mac')} bad MAC, {lora.get('rejected_replay')} replays")
        print(f"PASS in {time.monotonic() - tl.t0:.0f}s. Logs: {run}")
        if args.keep:
            print("--keep: everything still running; Ctrl+C to stop")
            signal.sigwait({signal.SIGINT, signal.SIGTERM})
        return 0
    except E2EFailed as err:
        print(f"\nFAIL: {err}\nLogs: {run}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        stack.stop()


if __name__ == "__main__":
    sys.exit(main())
