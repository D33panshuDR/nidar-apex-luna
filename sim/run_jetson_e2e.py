"""SITL test with the drone side on the scout's companion computer (Jetson) and the GCS on this laptop.

    pixi run jetson-e2e --jetson USER@JETSON_IP --gcs-host GCS_IP                 # fake detector
    pixi run jetson-e2e --jetson USER@JETSON_IP --gcs-host GCS_IP --deliveries 2   # (the default)
    pixi run jetson-e2e --jetson ... --gcs-host ... --detector real --images ~/frames-1280x720   # TensorRT detector

Here (GCS): rs_core (vehicle UDP ports on all interfaces) and rs_mission.
On the Jetson, over ssh (sim/jetson/scout_stack.sh): ArduCopter SITL, rs_air per drone bridging to this laptop, and
the scout's detector feeding rs_air through the pipeline UDP link (docs/reference/protocol.md section 5).

The scout flies an alternating lawnmower over the people in sim/jetson/air.yaml at 30 m with the 45 deg camera.
With --detector fake every person must be confirmed within --max-error-m of the truth (exit 0), and the table of
errors is printed. With --detector real the people in the images are not in the SITL world, so the test checks the
plumbing only: the DETECTOR health bit and target reports from the real pipeline. --deliveries N (default 2) runs
D1..DN (2 kits each) so targets can be confirmed, turns on automatic dispatch, and checks that the first task releases
a kit, returns and disarms. With --deliveries 0 nothing can be confirmed ("no kits"), so only the survey is checked.
"""
from __future__ import annotations

import argparse
import os
import shlex
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "py"), str(ROOT / "shared/py"), str(ROOT / "sim")]

from rs.v1 import routes_pb2 as routes
from rs_common.config import load_air, load_fleet
from rs_common.geo import EN, LatLon, LocalFrame
from rsctl.client import Gcs
from run_e2e import CORE_BIN, E2EFailed, Stack, Timeline, wait_for

DETECTOR_BIT = 4


def lawnmower(frame: LocalFrame, east: list[float], n0: float, n1: float, alt: float) -> list[routes.Waypoint]:
    """North-south lanes at the given east offsets, alternating direction."""
    wps = []
    for i, e in enumerate(east):
        a, b = (n0, n1) if i % 2 == 0 else (n1, n0)
        for n in (a, b):
            p = frame.to_latlon(EN(e, n))
            wps.append(routes.Waypoint(lat_deg=p.lat, lon_deg=p.lon, alt_rel_m=alt))
    return wps


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jetson", required=True, help="ssh destination, e.g. USER@JETSON_IP")
    ap.add_argument("--ssh-key", default="", help="private key for the Jetson (default: your ssh config / agent)")
    ap.add_argument("--remote-dir", default="nidar-apex-luna", help="repository on the Jetson (relative to ~)")
    ap.add_argument("--gcs-host", required=True, help="this laptop's address as the Jetson reaches it")
    ap.add_argument("--detector", choices=("fake", "real"), default="fake")
    ap.add_argument("--images", default="", help="--detector real: JPEG folder on the Jetson")
    ap.add_argument("--deliveries", type=int, default=2, choices=range(6), metavar="N",
                    help="delivery drones to run (D1..DN, 2 kits each); 0 = survey only")
    ap.add_argument("--fake-args", default="", help="extra options for sim/fake_pipeline.py, e.g. '--gnss-sigma-m 2.5'")
    ap.add_argument("--max-error-m", type=float, default=3.0)
    ap.add_argument("--keep", action="store_true", help="keep everything running at the end (attach the UI)")
    args = ap.parse_args()

    if not CORE_BIN.exists():
        sys.exit(f"{CORE_BIN} not found: run `pixi run build` first")
    air = load_air(ROOT / "sim/jetson")
    frame = LocalFrame(load_fleet(ROOT / "config").mission_origin.latlon())
    truth = [frame.to_en(LatLon(t.lat, t.lon)) for t in air.survey.sim_targets]
    run = ROOT / "runs" / time.strftime("jetson-e2e-%Y%m%d-%H%M%S")
    run.mkdir(parents=True)
    print(f"run directory {run}")
    py = sys.executable
    pp = {"PYTHONPATH": os.pathsep.join(str(ROOT / p) for p in ("py", "shared/py", "gcs/mission"))}
    vehicles = ",".join(["S1", *[f"D{i}" for i in range(1, args.deliveries + 1)]])
    ssh = ["ssh", "-tt", *(["-i", args.ssh_key, "-o", "IdentitiesOnly=yes"] if args.ssh_key else []), "-o", "ServerAliveInterval=5", args.jetson]
    remote_run = f"runs/{run.name}"
    remote = (f"cd {shlex.quote(args.remote_dir)} && sim/jetson/scout_stack.sh --gcs-host {shlex.quote(args.gcs_host)} "
              f"--detector {args.detector} --vehicles {vehicles} --run {remote_run}"
              + (f" --images {shlex.quote(args.images)}" if args.images else "")
              + (f" --fake-args {shlex.quote(args.fake_args)}" if args.fake_args else ""))
    stack = Stack(run)
    tl = Timeline()
    try:
        stack.start("rs_core", [str(CORE_BIN), "--config", "config", "--profile", "sitl", "--runs", str(run / "core"),
                                "--discovery-port", "0"])
        stack.start("rs_mission", [py, "-m", "rs_mission", "--config", "config", "--log-dir", str(run / "logs")], pp)
        stack.start("jetson", [*ssh, remote])
        g = Gcs("127.0.0.1:50051", actor="jetson-e2e", confirmed=True)
        wait_for("rs_core gRPC", lambda: bool(g.vehicles()), 30, stack)
        tl.mark(f"rs_core up; drone side starting on {args.jetson}")

        def ready(cs: str) -> bool:
            t = g.telemetry([cs]).get(cs)
            return bool(t and t.connected and t.ekf_ok and t.gps_fix >= 3 and t.home_set)

        def module(cs: str):  # type: ignore[no-untyped-def]
            return next((m for m in g.board().modules if m.vehicle == cs), None)

        wait_for(f"{vehicles} connected from the Jetson with GPS/EKF/home",
                 lambda: all(ready(cs) for cs in vehicles.split(",")), 240, stack, 2)
        tl.mark("drones connected through their rs_air bridges on the Jetson")
        wait_for("scout detector healthy (pipeline datagrams with pose)",
                 lambda: (m := module("S1")) is not None and bool(m.health & DETECTOR_BIT), 120, stack, 1)
        tl.mark("S1 rs_air: DETECTOR health bit set (pipeline link up)")
        if args.deliveries:
            g.set_auto_dispatch(True)
            tl.mark("automatic dispatch ON")

        g.takeoff("S1", 30, wait=True, wait_s=60)
        wait_for("S1 at survey altitude", lambda: g.telemetry(["S1"])["S1"].alt_rel_m > 27, 90, stack)
        tl.mark("S1 at 30 m")
        # 45 deg camera at 30 m: the footprint centre is 30 m ahead and about 50 m wide; lanes 40 m apart.
        wps = lawnmower(frame, [-50.0, -10.0, 30.0, 70.0], 10.0, 150.0, 30.0)
        route_id = g.follow_route("S1", wps, on_end="hold", acceptance_m=3, leg_timeout_s=120, source="jetson-e2e")
        tl.mark(f"S1 survey route {route_id}: {len(wps)} waypoints")

        def route_done() -> bool:
            r = next((r for r in g.routes_list() if r.route_id == route_id), None)
            if r is not None and r.state == "ABORTED":
                raise E2EFailed(f"survey route aborted: {r.reason}")
            return r is not None and r.state == "DONE"

        wait_for("survey route done", route_done, 600, stack, 2)
        tl.mark(f"survey done; {len(g.board().reports)} reports on the board")
        if args.detector == "fake":
            wait_for("every person confirmed",
                     lambda: sum(t.status in ("CONFIRMED", "TASKED", "DELIVERED") for t in g.board().targets)
                     >= len(truth), 30, stack, 2)
        g.rtl("S1")

        board = g.board()
        confirmed = [t for t in board.targets if t.status in ("CONFIRMED", "TASKED", "DELIVERED")]
        print(f"\n{len(board.reports)} reports, {len(board.targets)} targets, {len(confirmed)} confirmed")
        if args.detector == "real":
            if not board.reports:
                raise E2EFailed("no target reports from the real pipeline")
            tl.mark("real pipeline: reports reached the GCS")
        else:
            print(f"{'truth':>6} {'target':>7} {'error_m':>8} {'sigma_m':>8} {'n_obs':>6}")
            worst = 0.0
            used: set[int] = set()
            for i, tp in enumerate(truth):
                best = min(confirmed, key=lambda t: frame.to_en(LatLon(t.lat_deg, t.lon_deg)).dist(tp), default=None)
                if best is None:
                    raise E2EFailed(f"person {i} not confirmed")
                err = frame.to_en(LatLon(best.lat_deg, best.lon_deg)).dist(tp)
                used.add(best.id)
                worst = max(worst, err)
                print(f"{i:>6} {'T' + str(best.id):>7} {err:>8.2f} {best.sigma_m:>8.2f} {best.n_obs:>6}")
            extra = [t for t in confirmed if t.id not in used]
            print(f"extra confirmed targets (false or duplicate): {len(extra)}")
            if worst > args.max_error_m:
                raise E2EFailed(f"worst confirmed-target error {worst:.2f} m > {args.max_error_m} m")
            tl.mark(f"all {len(truth)} people confirmed; worst error {worst:.2f} m")

        if args.deliveries:
            wait_for("a delivery task", lambda: bool(g.board().tasks), 60, stack, 2)
            task_id = g.board().tasks[0].task_id
            tl.mark(f"task {task_id} dispatched to {g.board().tasks[0].vehicle}")
            seen: set[str] = set()

            def task_done() -> bool:
                k = next(k for k in g.board().tasks if k.task_id == task_id)
                for h in k.history:
                    if h.phase not in seen:
                        seen.add(h.phase)
                        tl.mark(f"task {task_id}: {h.phase}")
                if k.is_final and not {"RELEASED", "CONFIRMED"} & seen:
                    raise E2EFailed(f"task {task_id} ended {k.phase} {k.reason} without a release")
                return k.phase == "DONE"

            wait_for(f"task {task_id} done", task_done, 600, stack, 2)
            dv = next(k.vehicle for k in g.board().tasks if k.task_id == task_id)
            wait_for(f"{dv} disarmed at home", lambda: not g.telemetry([dv])[dv].armed, 240, stack, 2)
            tl.mark(f"{dv} delivered, returned and disarmed")
        print(f"\nPASS in {time.monotonic() - tl.t0:.0f}s. GCS logs: {run}; drone logs on the Jetson: "
              f"~/{args.remote_dir}/{remote_run}")
        if args.keep:
            print("--keep: everything still running; Ctrl+C to stop")
            signal.sigwait({signal.SIGINT, signal.SIGTERM})
        return 0
    except E2EFailed as err:
        print(f"\nFAIL: {err}\nGCS logs: {run}; drone logs on the Jetson: ~/{args.remote_dir}/{remote_run}",
              file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        stack.stop()
        # ssh -tt hangs up the remote session, which stops scout_stack.sh; make sure nothing is left behind.
        # The bracket in each pattern keeps pkill from matching (and killing) the shell that runs these commands.
        os.system(" ".join(shlex.quote(a) for a in ssh[:1] + ssh[2:]) +
                  " 'pkill -f \"[s]cout_stack.sh\"; pkill -f \"[s]itl_fleet.py\"; pkill -f \"[f]ake_pipeline\";"
                  " pkill -x nidar_pipeline; pkill -f \"[r]s_air --callsign\"; pkill -f \"[b]in/arducopter\"; sleep 3;"
                  " pkill -KILL -x nidar_pipeline; pkill -KILL -f \"[b]in/arducopter\"'"
                  " >/dev/null 2>&1")


if __name__ == "__main__":
    sys.exit(main())
