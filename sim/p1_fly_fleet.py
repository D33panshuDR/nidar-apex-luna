"""Gate G1 demo: fly the whole fleet through rs_core, using only the public gRPC API.

Prereqs (two terminals):  pixi run core     pixi run sitl-fleet
Then:                     pixi run fly-demo [--only S1,D1] [--alt-scale 1]

Steps: wait healthy -> takeoff each to its band -> goto a point 20 m out on its own bearing -> wait arrival
-> staggered RTL -> wait all disarmed. Exit code 0 only if every step passed for every vehicle.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "py"))

from rsctl import CommandRejected, Gcs, OutcomeTimeout

EARTH_R = 6378137.0


def offset(lat, lon, east, north):
    return (lat + math.degrees(north / EARTH_R), lon + math.degrees(east / (EARTH_R * math.cos(math.radians(lat)))))


def dist(a, b):
    dn = math.radians(b[0] - a[0]) * EARTH_R
    de = math.radians(b[1] - a[1]) * EARTH_R * math.cos(math.radians(a[0]))
    return math.hypot(dn, de)


def step(name):
    print(f"\n=== {name}  [{time.strftime('%H:%M:%S')}]")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", default="127.0.0.1:50051")
    ap.add_argument("--only", default="")
    ap.add_argument("--radius", type=float, default=20.0)
    ap.add_argument("--rtl-gap", type=float, default=8.0, help="seconds between RTLs")
    args = ap.parse_args()

    g = Gcs(args.addr, actor="g1-demo", confirmed=True)
    g.wait_ready(10)
    fleet = g.vehicles()
    if args.only:
        want = {c.strip().upper() for c in args.only.split(",")}
        fleet = [v for v in fleet if v.callsign.upper() in want]
    names = [v.callsign for v in fleet]
    band = {v.callsign: v.band_m for v in fleet}
    print(f"G1 fleet: {', '.join(f'{n}@{band[n]:.0f}m' for n in names)}")
    t0 = time.monotonic()
    failures: list[str] = []

    step("wait for all vehicles connected, 3D fix, EKF OK, home set")
    g.wait_for(lambda t: all(n in t and t[n].connected and t[n].gps_fix >= 3 and t[n].ekf_ok and t[n].home_set
                             for n in names), 180, "fleet ready")
    print("all ready")

    step("preflight: boot parameters really applied (RTL_ALT_M = band, FS_GCS_ENABLE = 1)")
    for n in names:
        rtl_alt = g.get_param(n, "RTL_ALT_M")
        fs_gcs = g.get_param(n, "FS_GCS_ENABLE")
        ok = abs(rtl_alt - band[n]) < 0.01 and fs_gcs == 1
        print(f"  {n}: RTL_ALT_M={rtl_alt:g} FS_GCS_ENABLE={fs_gcs:g} {'ok' if ok else 'MISMATCH'}")
        if not ok:
            failures.append(f"{n}: boot params not applied")
    if failures:
        print("G1 FAILED:\n  " + "\n  ".join(failures))
        return 1

    step("takeoff each vehicle to its altitude band")
    pending = set(names)
    deadline = time.monotonic() + 120
    while pending and time.monotonic() < deadline:
        for n in sorted(pending):
            try:
                g.takeoff(n, band[n], wait=True, wait_s=30)
                print(f"  {n}: takeoff accepted")
                pending.discard(n)
            except (CommandRejected, OutcomeTimeout) as e:
                print(f"  {n}: {e} (retrying: pre-arm checks can take a while after boot)")
        if pending:
            time.sleep(3)
    failures += [f"{n}: takeoff" for n in pending]
    flying = [n for n in names if n not in pending]
    g.wait_for(lambda t: all(t[n].alt_rel_m > band[n] - 1.5 for n in flying), 90, "band altitudes")
    print("all at band altitude:", {n: round(g.telemetry()[n].alt_rel_m, 1) for n in flying})

    step(f"goto: each vehicle {args.radius:.0f} m out on its own bearing")
    tel = g.telemetry()
    targets = {}
    for i, n in enumerate(flying):
        brg = 2 * math.pi * i / max(1, len(flying))
        targets[n] = offset(tel[n].home_lat_deg, tel[n].home_lon_deg, args.radius * math.sin(brg),
                            args.radius * math.cos(brg))
        try:
            g.goto(n, *targets[n], band[n], wait=True)
        except CommandRejected as e:
            failures.append(f"{n}: goto {e}")
    try:
        g.wait_for(lambda t: all(dist((t[n].lat_deg, t[n].lon_deg), targets[n]) < 2.5 for n in targets), 90,
                   "arrival at goto targets")
        print("all arrived")
    except OutcomeTimeout as e:
        failures.append(str(e))

    step(f"staggered RTL ({args.rtl_gap:.0f} s apart, each in its own RTL_ALT band)")
    # While returning, each vehicle must stay in its own band until it is over home: sample continuously,
    # including while the remaining RTLs are still being staggered.
    return_alt: dict[str, float] = {}
    rtl_sent: set[str] = set()

    def sample() -> None:
        t = g.telemetry()
        for n in rtl_sent - return_alt.keys():
            if dist((t[n].lat_deg, t[n].lon_deg), (t[n].home_lat_deg, t[n].home_lon_deg)) < 3:
                return_alt[n] = t[n].alt_rel_m

    for n in flying:
        try:
            g.rtl(n, wait=True)
            rtl_sent.add(n)
            print(f"  {n}: RTL")
        except (CommandRejected, OutcomeTimeout) as e:
            failures.append(f"{n}: rtl {e}")
        gap_end = time.monotonic() + args.rtl_gap
        while time.monotonic() < gap_end:
            sample()
            time.sleep(0.2)
    deadline = time.monotonic() + 120
    while len(return_alt) < len(rtl_sent) and time.monotonic() < deadline:
        sample()
        time.sleep(0.2)
    print("altitude when back over home:", {n: round(a, 1) for n, a in return_alt.items()})
    failures += [f"{n}: returned at {a:.1f} m, band {band[n]:.0f} m" for n, a in return_alt.items()
                 if abs(a - band[n]) > 2.0]
    failures += [f"{n}: never got back over home" for n in flying if n not in return_alt]
    try:
        g.wait_for(lambda t: all(not t[n].armed for n in flying), 240, "all landed and disarmed")
        print("all landed")
    except OutcomeTimeout as e:
        failures.append(str(e))

    step("result")
    print(f"duration {time.monotonic() - t0:.0f} s")
    if failures:
        print("G1 FAILED:\n  " + "\n  ".join(failures))
        return 1
    print("G1 PASSED: every vehicle took off, flew, returned and landed under GCS control")
    return 0


if __name__ == "__main__":
    sys.exit(main())
