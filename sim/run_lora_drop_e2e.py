"""A drop with the IP link down: survey, report, dispatch and delivery all over the LoRa backup link (ADR 0006).

    pixi run lora-drop-e2e                                   # S1 + D1, both on simulated air
    pixi run lora-drop-e2e --lora-drones D1 --gcs-lora /dev/ttyUSB0 --air-lora /dev/ttyUSB1
    pixi run lora-drop-e2e --lora-drones S1 --gcs-lora /dev/ttyUSB0 --air-lora /dev/ttyUSB1

Starts rs_core and rs_mission with automatic dispatch, one SITL per drone, and their rs_air bridges, as
sim/run_e2e.py does, with LoRa enabled on the drones named in --lora-drones. The IP link of those drones is
blacked out at the GCS (both directions) once the scout is at survey altitude, and stays down to the end.

With a drone's IP link down, the run checks that:
  scout:    the goto over the casualty, the target report and its acknowledgement, and the RTL go over LoRa;
  delivery: the task and every delivery phase go over LoRa, and the drone drops and comes home.

The bench has one GCS module and one drone module, so on real radios only one drone can be on LoRa: run once
with --lora-drones S1 and once with --lora-drones D1. A drone not in --lora-drones keeps its IP link.
"""
from __future__ import annotations

import argparse
import json
import os
import secrets
import shutil
import signal
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "py"), str(ROOT / "sim")]

from rsctl.client import Gcs
from run_e2e import CORE_BIN, E2EFailed, Stack, Timeline, wait_for
from run_lora_e2e import SIM_BASE_PORT

SIM_TARGET = (-35.362812, 149.165567)  # the casualty seeded in sim/e2e/air.yaml
FAULT_S = 600     # the longest blackout rs_core accepts
REARM_S = 300     # re-injected this often, so IP stays down for the whole run


def gcs_config(run: Path, device: str, module: str) -> Path:
    """A copy of config/ with the GCS module enabled on ``device``."""
    cfg = run / "config"
    shutil.copytree(ROOT / "config", cfg)
    policy = (cfg / "policy.yaml").read_text()
    for old, new in (("  enabled: false\n  device: /dev/ttyUSB0", f"  enabled: true\n  device: {device}"),
                     ("  module: {}", f"  module: {module}")):
        if old not in policy:
            raise E2EFailed(f"config/policy.yaml lora section changed; cannot find {old!r}")
        policy = policy.replace(old, new, 1)
    (cfg / "policy.yaml").write_text(policy)
    return cfg


def air_config(run: Path, callsign: str, device: str | None, module: str) -> Path:
    """sim/e2e/air.yaml for one drone, with LoRa on ``device`` (None: no LoRa)."""
    air = run / f"air-config-{callsign}"
    air.mkdir()
    text = (ROOT / "sim/e2e/air.yaml").read_text()
    if device is not None:
        text += f"lora:\n  enabled: true\n  device: {device}\n  module: {module}\n"
    (air / "air.yaml").write_text(text)
    return air


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scout", default="S1")
    ap.add_argument("--delivery", default="D1")
    ap.add_argument("--lora-drones", default=None, help="comma-separated callsigns on LoRa with IP down (default: both)")
    ap.add_argument("--gcs-lora", default=f"sim:{SIM_BASE_PORT}", help="GCS module serial port, or sim:<port>")
    ap.add_argument("--air-lora", default=f"sim:{SIM_BASE_PORT}", help="drone module serial port, or sim:<port>")
    ap.add_argument("--module", default="{}", help='tarang settings for every module, e.g. \'{data_rate: "SF8 / BW125"}\'')
    ap.add_argument("--keep", action="store_true", help="keep everything running after the checks")
    ap.add_argument("--timeout", type=float, default=900, help="seconds for the delivery")
    args = ap.parse_args()

    s, d = args.scout, args.delivery
    on_lora = set((args.lora_drones or f"{s},{d}").split(","))
    if not on_lora <= {s, d}:
        sys.exit(f"--lora-drones must name {s} and/or {d}")
    if not args.air_lora.startswith("sim:") and len(on_lora) > 1:
        sys.exit("a real drone module serves one drone: give --lora-drones one callsign")
    if not CORE_BIN.exists():
        sys.exit(f"{CORE_BIN} not found: run `pixi run build` first")
    run = ROOT / "runs" / time.strftime("lora-drop-e2e-%Y%m%d-%H%M%S")
    run.mkdir(parents=True)
    print(f"run directory {run}\nLoRa with IP down: {', '.join(sorted(on_lora))}")
    py = sys.executable
    pp = {"PYTHONPATH": os.pathsep.join(str(ROOT / p) for p in ("py", "shared/py", "uav", "gcs/mission"))}
    key = {"RS_LORA_KEY": secrets.token_hex(16)}  # never printed or written to the run directory
    stack = Stack(run)
    tl = Timeline()
    stop_rearm = threading.Event()
    try:
        cfg = gcs_config(run, args.gcs_lora, args.module)
        stack.start("rs_core", [str(CORE_BIN), "--config", str(cfg), "--profile", "sitl", "--runs", str(run / "core"),
                                "--discovery-port", "0"], key)
        stack.start("sitl", [py, "sim/sitl_fleet.py", "--config", str(cfg), "--only", f"{s},{d}", "--via-air",
                             "--workdir", str(run / "sitl")])
        manifest = run / "sitl" / "fleet.json"
        wait_for("SITL manifest", manifest.exists, 30, stack, 0.2)
        sysids: dict[str, int] = {}
        for v in json.loads(manifest.read_text()):
            cs = v["callsign"]
            sysids[cs] = v["sysid"]
            air = air_config(run, cs, args.air_lora if cs in on_lora else None, args.module)
            time.sleep(1.0)  # SITL opens its TCP port shortly after start
            stack.start(f"air-{cs}", [py, "-m", "rs_air", "--callsign", cs, "--fc", v["fc"], "--gcs", v["gcs"],
                                      "--config", str(cfg), "--air-config", str(air), "--state-dir",
                                      str(run / "air-state" / cs), "--log-dir", str(run / "logs")], {**pp, **key})
        stack.start("rs_mission", [py, "-m", "rs_mission", "--config", str(cfg), "--log-dir", str(run / "logs")], pp)

        g = Gcs("127.0.0.1:50051", actor="lora-drop-e2e", confirmed=True)
        wait_for("rs_core gRPC", lambda: bool(g.vehicles()), 30, stack)
        tl.mark("rs_core up")

        def tel(cs: str):  # generated protobuf type, untyped
            return g.telemetry([cs])[cs]

        def ready(cs: str) -> bool:
            t = g.telemetry([cs]).get(cs)
            return bool(t and t.connected and t.ekf_ok and t.gps_fix >= 3 and t.home_set)

        def lora_rx(cs: str) -> int:
            return int(g.dump().get("lora", {}).get("peers", {}).get(str(sysids[cs]), {}).get("rx_frames", 0))

        wait_for(f"{s} and {d} connected with GPS/EKF/home", lambda: ready(s) and ready(d), 180, stack, 2)
        tl.mark("both drones connected over IP")
        for cs in sorted(on_lora):
            wait_for(f"LoRa frames from {cs}", lambda cs=cs: lora_rx(cs) > 3, 60, stack, 1)
        tl.mark("LoRa heard from " + ", ".join(sorted(on_lora)))
        g.set_auto_dispatch(True)
        tl.mark("automatic dispatch ON")

        g.takeoff(s, 30, wait=True, wait_s=60)  # takeoff is not carried over LoRa
        wait_for(f"{s} at survey altitude", lambda: tel(s).alt_rel_m > 25, 60, stack)
        tl.mark(f"{s} at survey altitude in {tel(s).mode}")

        def blackout() -> None:
            for cs in sorted(on_lora):
                g.inject_fault(cs, blackout=True, duration_s=FAULT_S, transport="ip")

        def rearm() -> None:
            while not stop_rearm.wait(REARM_S):
                blackout()

        blackout()
        threading.Thread(target=rearm, daemon=True).start()
        for cs in sorted(on_lora):
            wait_for(f"{cs} LORA_ONLY", lambda cs=cs: tel(cs).link_state == "LORA_ONLY", 30, stack, 0.5)
        tl.mark("IP blacked out at the GCS; LORA_ONLY: " + ", ".join(sorted(on_lora)))

        g.goto(s, SIM_TARGET[0], SIM_TARGET[1], 30)
        tl.mark(f"{s} sent over the casualty" + (" (goto over LoRa)" if s in on_lora else ""))

        wait_for("target report", lambda: len(g.board().reports) > 0, 180, stack)
        r = g.board().reports[0]
        tl.mark(f"target report: {r.scout} track {r.track_id} at {r.lat_deg:.6f},{r.lon_deg:.6f} sigma {r.sigma_m:.1f} m")
        wait_for("target confirmed by rs_mission",
                 lambda: any(t.status in ("CONFIRMED", "TASKED", "DELIVERED") for t in g.board().targets), 90, stack)
        tgt = next(t for t in g.board().targets if t.status in ("CONFIRMED", "TASKED", "DELIVERED"))
        tl.mark(f"target T{tgt.id} confirmed ({tgt.note})")
        wait_for("delivery task dispatched", lambda: any(k.target_id == tgt.id for k in g.board().tasks), 90, stack)
        task = next(k for k in g.board().tasks if k.target_id == tgt.id)
        tl.mark(f"task {task.task_id} sent to {task.vehicle} (drop {task.lat_deg:.6f},{task.lon_deg:.6f})")
        g.rtl(s, wait=True, wait_s=60)
        tl.mark(f"{s} sent home" + (" over LoRa, acknowledged" if s in on_lora else ""))

        seen: set[str] = set()

        def task_done() -> bool:
            k = next(k for k in g.board().tasks if k.task_id == task.task_id)
            for h in k.history:
                if h.phase not in seen:
                    seen.add(h.phase)
                    tl.mark(f"task {task.task_id}: {h.phase}{(' ' + k.reason) if k.reason and k.is_final else ''}")
            if k.is_final and not {"RELEASED", "CONFIRMED"} & seen:
                raise E2EFailed(f"task {task.task_id} ended {k.phase} {k.reason} without a release")
            return k.phase == "DONE"

        wait_for(f"task {task.task_id} done", task_done, args.timeout, stack)
        for cs in (task.vehicle, s):
            wait_for(f"{cs} landed and disarmed", lambda cs=cs: not tel(cs).armed, 240, stack, 2)
            tl.mark(f"{cs} disarmed at home")
        still = [cs for cs in sorted(on_lora) if tel(cs).link_state != "LORA_ONLY"]
        if still:
            raise E2EFailed(f"IP was expected down to the end, but {still} left LORA_ONLY")
        wait_for("target marked DELIVERED",
                 lambda: next(t for t in g.board().targets if t.id == tgt.id).status == "DELIVERED", 30, stack)
        tl.mark(f"target T{tgt.id} DELIVERED, with IP down for " + ", ".join(sorted(on_lora)))

        lora = g.dump().get("lora", {})
        frames = ", ".join(f"{cs} {lora_rx(cs)}" for cs in sorted(on_lora))
        print(f"\nLoRa: {lora.get('beacons')} beacons, frames received {frames}, "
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
        stop_rearm.set()
        stack.stop()


if __name__ == "__main__":
    sys.exit(main())
