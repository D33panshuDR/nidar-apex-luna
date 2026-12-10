"""Waypoint following in SITL: rs_planning plans a coverage of an area for two scouts, rs_core flies it.

    pixi run sim-routes               # S1 + S2, 100 m x 100 m area north of the pad
    pixi run sim-routes --keep        # leave everything running at the end (attach the UI: pixi run ui)

Starts rs_core (profile sitl) and one ArduCopter SITL per scout (sim/sitl_fleet.py) in runs/routes-<time>/,
takes both scouts off to their band, plans the coverage with rs_planning.plan_coverage, sends it with
rs_planning.send_routes, then checks:

  * pausing S1 mid-leg stops it (held within 1.5 m for 3 s) and resume moves it on along the same route,
  * every waypoint of both routes is reached (route state DONE, current == number of waypoints),
  * on_end RTL brings both scouts home and they disarm.

Exit code 0 only if all checks pass. Shares the process harness with sim/run_e2e.py.
"""
from __future__ import annotations

import argparse
import signal
import sys
import time

from run_e2e import CORE_BIN, ROOT, E2EFailed, Stack, Timeline, wait_for

sys.path[:0] = [str(ROOT / p) for p in ("py", "shared/py", "gcs/planning")]

from rs_common.geo import EN, LatLon, LocalFrame
from rs_planning.coverage import plan_coverage
from rs_planning.route import RouteEnd
from rs_planning.send import send_routes
from rsctl.client import Gcs

ORIGIN = LatLon(-35.363262, 149.165237)  # config/fleet.yaml mission_origin (SITL pad)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scouts", default="S1,S2")
    ap.add_argument("--spacing", type=float, default=25.0, help="lane spacing, m")
    ap.add_argument("--keep", action="store_true", help="keep everything running after the checks")
    ap.add_argument("--timeout", type=float, default=600, help="seconds for the routes")
    args = ap.parse_args()
    scouts = args.scouts.split(",")

    if not CORE_BIN.exists():
        sys.exit(f"{CORE_BIN} not found: run `pixi run build` first")
    run = ROOT / "runs" / time.strftime("routes-%Y%m%d-%H%M%S")
    run.mkdir(parents=True)
    print(f"run directory {run}")
    stack = Stack(run)
    tl = Timeline()
    try:
        stack.start("rs_core", [str(CORE_BIN), "--config", "config", "--profile", "sitl", "--runs", str(run / "core"),
                                "--discovery-port", "0"])
        stack.start("sitl", [sys.executable, "sim/sitl_fleet.py", "--config", "config", "--only", args.scouts,
                             "--workdir", str(run / "sitl")])
        g = Gcs("127.0.0.1:50051", actor="sim-routes", confirmed=True)
        wait_for("rs_core gRPC", lambda: bool(g.vehicles()), 30, stack)
        tl.mark("rs_core up")

        def ready(cs: str) -> bool:
            t = g.telemetry([cs]).get(cs)
            return bool(t and t.connected and t.ekf_ok and t.gps_fix >= 3 and t.home_set)

        wait_for(f"{args.scouts} connected with GPS/EKF/home", lambda: all(ready(s) for s in scouts), 180, stack, 2)
        tl.mark("scouts connected (EKF, GPS, home)")
        bands = {v.callsign: v.band_m for v in g.vehicles()}
        for s in scouts:
            g.takeoff(s, bands[s], wait=True, wait_s=60)
        wait_for("scouts at their band", lambda: all(
            g.telemetry([s])[s].alt_rel_m > bands[s] - 2 for s in scouts), 90, stack)
        tl.mark("scouts airborne at their bands: " + ", ".join(f"{s} {bands[s]:.0f} m" for s in scouts))

        frame = LocalFrame(ORIGIN)
        area = [frame.to_latlon(EN(e, n)) for e, n in ((-50, 40), (50, 40), (50, 140), (-50, 140))]
        routes = plan_coverage(area, scouts, args.spacing, frame, start=ORIGIN, on_end=RouteEnd.RTL)
        ids = send_routes(g, routes)
        n_wp = {r.vehicle: len(r.waypoints) for r in routes}
        tl.mark("routes sent: " + ", ".join(f"{v} route {ids[v]} ({n_wp[v]} wp)" for v in scouts))

        def route(v: str):
            return next(r for r in g.routes_list() if r.route_id == ids[v])

        first = scouts[0]

        def cruising() -> bool:  # mid-leg and moving, so a pause has something to stop
            r = route(first)
            return r.current >= 1 and r.distance_to_next_m > 15 and g.telemetry([first])[first].groundspeed_mps > 3
        wait_for(f"{first} cruising on leg 2", cruising, 120, stack, 0.2)
        tl.mark(f"{first} cruising at {g.telemetry([first])[first].groundspeed_mps:.1f} m/s; pausing")
        g.pause_route(ids[first])
        wait_for(f"{first} stopped", lambda: g.telemetry([first])[first].groundspeed_mps < 0.5, 30, stack, 0.5)
        time.sleep(1)  # the core re-anchors the hold where it stopped (next 5 Hz tick + link)
        here = g.telemetry([first])[first]
        time.sleep(3)
        later = g.telemetry([first])[first]
        drift = LocalFrame(LatLon(here.lat_deg, here.lon_deg)).to_en(LatLon(later.lat_deg, later.lon_deg)).norm()
        if route(first).state != "PAUSED" or drift > 1.5:
            raise E2EFailed(f"{first} not held by pause: state {route(first).state}, drifted {drift:.1f} m in 3 s")
        tl.mark(f"{first} stopped and held ({drift:.1f} m in 3 s, route PAUSED at waypoint {route(first).current + 1})")
        g.resume_route(ids[first])
        wait_for(f"{first} moving again", lambda: g.telemetry([first])[first].groundspeed_mps > 2, 30, stack, 0.5)
        tl.mark(f"{first} resumed and moving")

        seen: dict[str, int] = {v: 0 for v in scouts}

        def all_done() -> bool:
            for v in scouts:
                r = route(v)
                if r.state == "ABORTED":
                    raise E2EFailed(f"{v} route {r.route_id} aborted: {r.reason}")
                while seen[v] < r.current:
                    seen[v] += 1
                    tl.mark(f"{v} waypoint {seen[v]}/{len(r.waypoints)} reached")
            return all(route(v).state == "DONE" and route(v).current == n_wp[v] for v in scouts)

        wait_for("both routes complete", all_done, args.timeout, stack)
        tl.mark("both routes DONE; RTL")
        wait_for("scouts landed and disarmed", lambda: all(not g.telemetry([s])[s].armed for s in scouts), 240, stack, 2)
        tl.mark("scouts disarmed at home")
        print(f"\nPASS: routes flown in {time.monotonic() - tl.t0:.0f}s. Logs: {run}")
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
