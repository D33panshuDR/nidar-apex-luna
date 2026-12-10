"""End-to-end pipeline in SITL: survey -> report -> confirm -> dispatch -> release -> RTL.

    pixi run e2e                      # S1 + D1, automatic dispatch
    pixi run e2e --manual             # dispatch from this script instead of rs_mission's auto mode
    pixi run e2e --keep               # leave everything running at the end (attach the UI: pixi run ui)

Starts, in one run directory (runs/e2e-<time>/):
  rs_core          (build/debug/apps/rs_core/rs_core, profile sitl)
  ArduCopter SITL  one per drone, SERIAL0 on TCP (sim/sitl_fleet.py --via-air)
  rs_air           one per drone, bridging its SITL to rs_core like mavlink-router on the real drone
  rs_mission       target fusion + dispatch

then flies the scout over the seeded casualty (sim/e2e/air.yaml) and checks every step of the pipeline,
printing a timeline. Exit code 0 only if the kit was released and the delivery drone came home and disarmed.
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "py")]

from rsctl.client import Gcs

CORE_BIN = ROOT / "build" / "debug" / "apps" / "rs_core" / "rs_core"


class E2EFailed(Exception):
    pass


class Stack:
    """Child processes, started in order and stopped in reverse."""

    def __init__(self, run: Path) -> None:
        self.run = run
        self.procs: list[tuple[str, subprocess.Popen[bytes]]] = []

    def start(self, name: str, cmd: list[str], env: dict[str, str] | None = None) -> subprocess.Popen[bytes]:
        log = open(self.run / f"{name}.out", "wb")  # noqa: SIM115 - lives as long as the process
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                             env={**os.environ, **(env or {})})
        self.procs.append((name, p))
        print(f"  started {name:<12} pid {p.pid}  log {log.name}")
        return p

    def check_alive(self) -> None:
        for name, p in self.procs:
            if p.poll() is not None:
                raise E2EFailed(f"{name} exited with {p.returncode}; see {self.run / (name + '.out')}")

    def stop(self) -> None:
        for _, p in reversed(self.procs):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        deadline = time.monotonic() + 10
        for _, p in reversed(self.procs):
            try:
                p.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)


class Timeline:
    def __init__(self) -> None:
        self.t0 = time.monotonic()
        self.steps: list[tuple[float, str]] = []

    def mark(self, what: str) -> None:
        t = time.monotonic() - self.t0
        self.steps.append((t, what))
        print(f"  [{t:6.1f}s] {what}", flush=True)


def wait_for(what: str, pred: Callable[[], bool], timeout_s: float, stack: Stack, period_s: float = 1.0) -> None:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        stack.check_alive()
        try:
            if pred():
                return
        except E2EFailed:
            raise
        except Exception as err:  # noqa: BLE001 - the core may still be starting; keep waiting, report at timeout
            last = err
        else:
            last = None
        time.sleep(period_s)
    raise E2EFailed(f"timed out after {timeout_s:.0f}s waiting for: {what}" + (f" (last error: {last})" if last else ""))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scout", default="S1")
    ap.add_argument("--delivery", default="D1")
    ap.add_argument("--manual", action="store_true", help="dispatch from this script instead of auto mode")
    ap.add_argument("--keep", action="store_true", help="keep everything running after the checks")
    ap.add_argument("--timeout", type=float, default=600, help="seconds for the whole pipeline")
    args = ap.parse_args()

    if not CORE_BIN.exists():
        sys.exit(f"{CORE_BIN} not found: run `pixi run build` first")
    run = ROOT / "runs" / time.strftime("e2e-%Y%m%d-%H%M%S")
    run.mkdir(parents=True)
    print(f"run directory {run}")
    py = sys.executable
    pp = {"PYTHONPATH": os.pathsep.join(str(ROOT / p) for p in ("py", "shared/py", "uav", "gcs/mission"))}
    stack = Stack(run)
    tl = Timeline()
    try:
        stack.start("rs_core", [str(CORE_BIN), "--config", "config", "--profile", "sitl", "--runs", str(run / "core"),
                                "--discovery-port", "0"])
        stack.start("sitl", [py, "sim/sitl_fleet.py", "--config", "config", "--only", f"{args.scout},{args.delivery}",
                             "--via-air", "--workdir", str(run / "sitl")])
        manifest = run / "sitl" / "fleet.json"
        wait_for("SITL manifest", manifest.exists, 30, stack, 0.2)
        for v in json.loads(manifest.read_text()):
            cs = v["callsign"]
            time.sleep(1.0)  # SITL opens its TCP port shortly after start
            stack.start(f"air-{cs}", [py, "-m", "rs_air", "--callsign", cs, "--fc", v["fc"], "--gcs", v["gcs"],
                                      "--config", "config", "--air-config", "sim/e2e", "--state-dir",
                                      str(run / "air-state" / cs), "--log-dir", str(run / "logs")], pp)
        stack.start("rs_mission", [py, "-m", "rs_mission", "--config", "config", "--log-dir", str(run / "logs")], pp)

        g = Gcs("127.0.0.1:50051", actor="e2e", confirmed=True)
        wait_for("rs_core gRPC", lambda: bool(g.vehicles()), 30, stack)
        tl.mark("rs_core up")

        def ready(cs: str) -> bool:
            t = g.telemetry([cs]).get(cs)
            return bool(t and t.connected and t.ekf_ok and t.gps_fix >= 3 and t.home_set)

        def modules() -> set[str]:
            return {m.vehicle for m in g.board().modules}

        wait_for(f"{args.scout} and {args.delivery} connected with GPS/EKF/home",
                 lambda: ready(args.scout) and ready(args.delivery), 180, stack, 2)
        tl.mark("both drones connected through their rs_air bridge (EKF, GPS, home)")
        wait_for("RS_MODULE_STATUS from both rs_air", lambda: {args.scout, args.delivery} <= modules(), 30, stack)
        tl.mark("rs_air module status heard from both drones")

        if not args.manual:
            g.set_auto_dispatch(True)
            tl.mark("automatic dispatch ON")

        sim_target = (-35.362812, 149.165567)
        g.takeoff(args.scout, 30, wait=True, wait_s=60)
        tl.mark(f"{args.scout} took off")
        wait_for(f"{args.scout} at survey altitude", lambda: g.telemetry([args.scout])[args.scout].alt_rel_m > 25, 60, stack)
        g.goto(args.scout, sim_target[0], sim_target[1], 30)
        tl.mark(f"{args.scout} sent over the casualty")

        wait_for("RS_TARGET_REPORT from the scout", lambda: len(g.board().reports) > 0, 120, stack)
        r = g.board().reports[0]
        tl.mark(f"target report: {r.scout} track {r.track_id} at {r.lat_deg:.6f},{r.lon_deg:.6f} sigma {r.sigma_m:.1f} m")
        wait_for("target confirmed by rs_mission",
                 lambda: any(t.status in ("CONFIRMED", "TASKED", "DELIVERED") for t in g.board().targets), 60, stack)
        tgt = next(t for t in g.board().targets if t.status in ("CONFIRMED", "TASKED", "DELIVERED"))
        tl.mark(f"target T{tgt.id} confirmed ({tgt.note})")

        if args.manual:
            from rs_common.geo import EN, LatLon, LocalFrame
            f = LocalFrame(LatLon(tgt.lat_deg, tgt.lon_deg))
            drop = f.to_latlon(EN(0, -3.0))  # 3 m south of the person
            task_id = g.dispatch(args.delivery, drop.lat, drop.lon, tgt.id)
        else:
            wait_for("delivery task dispatched", lambda: any(k.target_id == tgt.id for k in g.board().tasks), 60, stack)
            task_id = next(k.task_id for k in g.board().tasks if k.target_id == tgt.id)
        task = next(k for k in g.board().tasks if k.task_id == task_id)
        tl.mark(f"task {task_id} sent to {task.vehicle} (drop {task.lat_deg:.6f},{task.lon_deg:.6f})")
        g.rtl(args.scout)
        tl.mark(f"{args.scout} sent home")

        seen: set[str] = set()

        def task_done() -> bool:
            k = next(k for k in g.board().tasks if k.task_id == task_id)
            for h in k.history:
                if h.phase not in seen:
                    seen.add(h.phase)
                    tl.mark(f"task {task_id}: {h.phase}{(' ' + k.reason) if k.reason and k.is_final else ''}")
            if k.is_final and not {"RELEASED", "CONFIRMED"} & seen:
                raise E2EFailed(f"task {task_id} ended {k.phase} {k.reason} without a release")
            return k.phase == "DONE"

        wait_for(f"task {task_id} done", task_done, args.timeout, stack)
        wait_for(f"{task.vehicle} landed and disarmed", lambda: not g.telemetry([task.vehicle])[task.vehicle].armed,
                 180, stack, 2)
        tl.mark(f"{task.vehicle} disarmed at home")
        wait_for("target marked DELIVERED",
                 lambda: next(t for t in g.board().targets if t.id == tgt.id).status == "DELIVERED", 15, stack)
        tl.mark(f"target T{tgt.id} DELIVERED")
        print(f"\nPASS: pipeline complete in {time.monotonic() - tl.t0:.0f}s. Logs: {run}")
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
