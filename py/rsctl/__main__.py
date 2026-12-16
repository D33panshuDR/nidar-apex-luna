"""rsctl - poke rs_core from a terminal.

Examples:
  rsctl ls                         rsctl telem --watch
  rsctl takeoff D1 12 --wait       rsctl goto D1 -35.3632 149.1652 15
  rsctl rtl all                    rsctl abort --land
  rsctl fs inject D1 battery_low --for 20
  rsctl fault D2 --loss 40 --for 30          rsctl fault --clear
  rsctl events --replay 50 --follow          rsctl dump
  rsctl add D6 16 delivery 14566 --band 29   rsctl rm D6
  rsctl diag D1                    rsctl discovered
  rsctl preflight D1               rsctl fence show
  rsctl fence set --alt 45 --save -- 23.2910,77.2730 23.2910,77.2750 23.2930,77.2750
  rsctl fence upload D1
  rsctl param list D1 FENCE        rsctl param save D1 d1-good.param
  rsctl param diff D1 d1-good.param          rsctl -y param load D1 preset:scout-good
  rsctl -y sysid D1 21 --save      rsctl -y gcs-sysid 254
  rsctl signal D1 --band 50        rsctl signal --csv > walk.csv
  rsctl goto-group scouts -35.3632 149.1652 --spacing 8
  rsctl board                      rsctl dispatch D1 -35.3632 149.1652 --target 4
  rsctl auto on                    rsctl abort-task 3
  rsctl detection S1 on|off        (start/stop a scout's camera, detector, geotagging and video)
  rsctl -y route start S1 --end rtl -- -35.3630,149.1650 -35.3635,149.1655,25,3
  rsctl route ls                   rsctl route pause 2 | resume 2 | cancel 2
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import grpc
from rs.v1 import routes_pb2

from . import console as console_cli
from .client import CommandRejected, Gcs, OutcomeTimeout


def parse_waypoint(s: str) -> routes_pb2.Waypoint:
    """Parse ``LAT,LON[,ALT[,HOLD]]`` (degrees, metres above home, seconds). ALT 0 or omitted = band altitude."""
    parts = s.split(",")
    try:
        nums = [float(x) for x in parts]
    except ValueError:
        raise argparse.ArgumentTypeError(f"waypoint {s!r}: numbers expected, as LAT,LON[,ALT[,HOLD]]") from None
    if not 2 <= len(nums) <= 4:
        raise argparse.ArgumentTypeError(f"waypoint {s!r}: expected LAT,LON[,ALT[,HOLD]]")
    lat, lon, alt, hold = (*nums, 0.0, 0.0)[:4]
    if not (-90 <= lat <= 90 and -180 <= lon <= 180 and alt >= 0 and hold >= 0):
        raise argparse.ArgumentTypeError(f"waypoint {s!r}: out of range")
    return routes_pb2.Waypoint(lat_deg=lat, lon_deg=lon, alt_rel_m=alt, hold_s=hold)


def parse_corner(s: str) -> tuple[float, float]:
    """Parse one geofence corner ``LAT,LON`` (degrees)."""
    try:
        lat, lon = (float(x) for x in s.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"corner {s!r}: expected LAT,LON") from None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise argparse.ArgumentTypeError(f"corner {s!r}: out of range")
    return lat, lon


def _fmt_row(t) -> str:
    return (f"{t.callsign:<4} {('UP' if t.connected else 'DOWN'):<5} {'RX_ONLY' if t.uplink_state == 'BLOCKED' else t.link_state:<13} {t.mode:<10} "
            f"{'ARMED' if t.armed else 'disarm':<6} {t.alt_rel_m:6.1f}m {t.groundspeed_mps:5.1f}m/s "
            f"bat {t.battery_pct:>3}% fix {t.gps_fix} sats {t.sats:>2} hdop {t.hdop:4.2f} "
            f"{t.health:<8} fs {t.safety_action:<4} {', '.join(t.health_reasons)[:40]}")


def _print_ack(ack, as_json: bool) -> None:
    if as_json:
        print(json.dumps({"accepted": ack.accepted, "command_id": ack.command_id,
                          "correlation_id": ack.correlation_id, "sub_command_ids": list(ack.sub_command_ids)}))
    else:
        if not ack.command_id:  # admin requests (add, remove, auto, ...) complete immediately
            print("ok")
            return
        subs = f" ({len(ack.sub_command_ids)} vehicles)" if len(ack.sub_command_ids) > 1 else ""
        print(f"accepted {ack.command_id}{subs} corr={ack.correlation_id}")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="rsctl", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--addr", default=os.environ.get("RS_CORE_ADDR", "127.0.0.1:50051"))
    p.add_argument("--actor", default=os.environ.get("USER", "rsctl"))
    p.add_argument("-y", "--yes", action="store_true", help="confirm interventions (competition profile)")
    p.add_argument("--json", action="store_true")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ls", help="list vehicles")
    t = sub.add_parser("telem", help="telemetry table")
    t.add_argument("vehicles", nargs="*")
    t.add_argument("--watch", action="store_true")
    t.add_argument("--rate", type=float, default=2)
    sub.add_parser("state", help="mission state")
    sub.add_parser("dump", help="core internal state (dev)")

    def wait_opt(sp):
        sp.add_argument("--wait", action="store_true", help="wait for the vehicle outcome")
        return sp

    a = wait_opt(sub.add_parser("arm")); a.add_argument("vehicle"); a.add_argument("--force", action="store_true")
    a = wait_opt(sub.add_parser("disarm")); a.add_argument("vehicle"); a.add_argument("--force", action="store_true")
    a = wait_opt(sub.add_parser("mode")); a.add_argument("vehicle"); a.add_argument("mode")
    a = wait_opt(sub.add_parser("takeoff")); a.add_argument("vehicle"); a.add_argument("alt", type=float)
    a = wait_opt(sub.add_parser("goto")); a.add_argument("vehicle")
    a.add_argument("lat", type=float); a.add_argument("lon", type=float); a.add_argument("alt", type=float)
    a.add_argument("--bypass", action="store_true", help="skip fence/deconfliction (dev profile only)")
    a = wait_opt(sub.add_parser("home", help="move a drone's home (RTL and failsafe destination)")); a.add_argument("vehicle")
    a.add_argument("lat", type=float); a.add_argument("lon", type=float)
    for name in ("hold", "rtl", "land"):
        a = wait_opt(sub.add_parser(name)); a.add_argument("vehicle", nargs="?", default="all")
    a = wait_opt(sub.add_parser("servo")); a.add_argument("vehicle"); a.add_argument("channel", type=int); a.add_argument("pwm", type=int)
    pr = sub.add_parser("param"); ps = pr.add_subparsers(dest="pcmd", required=True)
    g = ps.add_parser("get"); g.add_argument("vehicle"); g.add_argument("name")
    s = ps.add_parser("set"); s.add_argument("vehicle"); s.add_argument("name"); s.add_argument("value", type=float)

    a = ps.add_parser("list", help="every parameter, or those containing TEXT (reads them from the drone the first time)")
    a.add_argument("vehicle"); a.add_argument("text", nargs="?", default="")
    a.add_argument("--read", action="store_true", help="read them from the drone again")
    a = ps.add_parser("save", help="read every parameter and write a .param file"); a.add_argument("vehicle"); a.add_argument("file", type=Path)
    for name, text in (("diff", "what a .param file would change"), ("load", "write the differences to a disarmed drone")):
        a = ps.add_parser(name, help=text); a.add_argument("vehicle")
        a.add_argument("source", metavar="FILE|preset:NAME")
        a.add_argument("--all", action="store_true", help="also calibration, sensor and MAVLink IDs, which belong to one airframe")
    ps.add_parser("presets", help="presets saved on the core's computer")
    a = ps.add_parser("save-preset", help="save the drone's parameters as a preset"); a.add_argument("vehicle"); a.add_argument("name")
    a.add_argument("--overwrite", action="store_true")
    sub.add_parser("reboot", help="restart a disarmed drone's autopilot").add_argument("vehicle")
    a = sub.add_parser("sysid", help="change a disarmed drone's MAVLink ID (its autopilot may restart)")
    a.add_argument("vehicle"); a.add_argument("sysid", type=int); a.add_argument("--save", action="store_true", help="also edit the core's fleet.yaml")
    a = sub.add_parser("gcs-sysid", help="show or change the core's own MAVLink ID, in fleet.yaml and every connected drone")
    a.add_argument("sysid", type=int, nargs="?")
    a = sub.add_parser("signal", help="link quality by distance from the pad")
    a.add_argument("vehicle", nargs="?", default=""); a.add_argument("--band", type=float, default=25, help="distance step, m")
    a.add_argument("--csv", action="store_true", help="print every sample instead"); a.add_argument("--clear", action="store_true")

    a = sub.add_parser("abort"); a.add_argument("--land", action="store_true", help="LAND_ALL instead of HOLD_ALL")
    sub.add_parser("recall", help="RTL all")

    e = sub.add_parser("events"); e.add_argument("--types", nargs="*", default=[]); e.add_argument("--vehicle", default="")
    e.add_argument("--replay", type=int, default=20); e.add_argument("--follow", action="store_true")
    e.add_argument("--min-severity", type=int, default=0)

    fs = sub.add_parser("fs", help="failsafe injection (dev)"); fss = fs.add_subparsers(dest="fcmd", required=True)
    i = fss.add_parser("inject"); i.add_argument("vehicle")
    i.add_argument("kind", choices=["battery_low", "battery_critical", "geofence_breach", "gps_loss"])
    i.add_argument("--for", dest="duration", type=float, default=30)
    c = fss.add_parser("clear"); c.add_argument("vehicle", nargs="?", default="all")

    f = sub.add_parser("fault", help="link fault injection (dev)")
    f.add_argument("vehicle", nargs="?", default="all")
    f.add_argument("--loss", type=float, default=0); f.add_argument("--delay", type=int, default=0)
    f.add_argument("--jitter", type=int, default=0); f.add_argument("--blackout", action="store_true")
    f.add_argument("--dir", default="both", choices=["both", "uplink_only", "downlink_only"])
    f.add_argument("--for", dest="duration", type=float, default=30); f.add_argument("--clear", action="store_true")

    c = sub.add_parser("console", help="MAVLink command line for one drone (type 'help' inside)")
    c.add_argument("vehicle")
    c.add_argument("-c", dest="lines", action="append", default=[], metavar="LINE",
                   help="run LINE and exit (repeatable; stops at the first failure)")
    c = sub.add_parser("cmd", help="raw COMMAND_LONG (dev)"); c.add_argument("vehicle"); c.add_argument("command", type=int)
    c.add_argument("params", nargs="*", type=float); c.add_argument("--wait", action="store_true")
    a = sub.add_parser("add", help="add a drone to the running core")
    a.add_argument("callsign"); a.add_argument("sysid", type=int)
    a.add_argument("role", choices=["scout", "delivery"]); a.add_argument("udp_port", type=int)
    a.add_argument("--band", type=float, default=20); a.add_argument("--remote", default="", help="fixed host:port")
    a.add_argument("--kit", action="append", default=[], metavar="SLOT:SERVO", help="kit slot and servo channel")
    a = sub.add_parser("rm", help="remove a drone"); a.add_argument("vehicle"); a.add_argument("--force", action="store_true")
    a = sub.add_parser("diag", help="connection diagnostics for one drone"); a.add_argument("vehicle")
    a = sub.add_parser("preflight", help="pre-flight checklist for one drone (exit code 1 if a check fails)")
    a.add_argument("vehicle")
    fe = sub.add_parser("fence", help="geofence of the fleet"); fes = fe.add_subparsers(dest="gcmd", required=True)
    fes.add_parser("show", help="the geofence in use")
    a = fes.add_parser("set", help="use a new geofence now (put -- before negative coordinates)")
    a.add_argument("corners", nargs="+", type=parse_corner, metavar="LAT,LON")
    a.add_argument("--alt", type=float, required=True, help="ceiling above home, m")
    a.add_argument("--save", action="store_true", help="also write the core's policy.yaml")
    fes.add_parser("upload", help="write it to one disarmed drone's autopilot").add_argument("vehicle")
    sub.add_parser("discovered", help="MAVLink systems heard but not in the fleet")
    sub.add_parser("export", help="print the current fleet as fleet.yaml")
    a = wait_opt(sub.add_parser("goto-group", help="send several drones to one point"))
    a.add_argument("vehicles", help='"all", "scouts", "delivery" or "S1,D2"')
    a.add_argument("lat", type=float); a.add_argument("lon", type=float)
    a.add_argument("--alt", type=float, default=0, help="0 = each drone at its band")
    a.add_argument("--spacing", type=float, default=5); a.add_argument("--bypass", action="store_true")
    sub.add_parser("board", help="targets, delivery tasks and rs_air module status")
    a = sub.add_parser("dispatch", help="send a delivery drone to a drop point")
    a.add_argument("vehicle"); a.add_argument("lat", type=float); a.add_argument("lon", type=float)
    a.add_argument("--target", type=int, default=0); a.add_argument("--drop-alt", type=float, default=0)
    a.add_argument("--expiry", type=int, default=0)
    a = sub.add_parser("abort-task", help="abort a delivery task"); a.add_argument("task_id", type=int)
    a = sub.add_parser("auto", help="automatic dispatch by rs_mission"); a.add_argument("state", choices=["on", "off"])
    a = sub.add_parser("detection", help="start/stop a scout's detection and geotagging pipeline (and its video)")
    a.add_argument("vehicle"); a.add_argument("state", choices=["on", "off"])
    rt = sub.add_parser("route", help="waypoint following"); rts = rt.add_subparsers(dest="rcmd", required=True)
    a = rts.add_parser("start", help="fly waypoints (put -- before negative coordinates)")
    a.add_argument("vehicle"); a.add_argument("waypoints", nargs="+", type=parse_waypoint, metavar="LAT,LON[,ALT[,HOLD]]")
    a.add_argument("--end", choices=["hold", "rtl", "land"], default="hold")
    a.add_argument("--acceptance", type=float, default=0, help="reached radius, m (default 2)")
    a.add_argument("--leg-timeout", type=float, default=0, help="s per leg (default 120)")
    rts.add_parser("ls", help="routes, running first")
    for name in ("pause", "resume", "cancel"):
        rts.add_parser(name).add_argument("route_id", type=int)
    ll = sub.add_parser("loglevel"); ll.add_argument("level"); ll.add_argument("--module", default="")
    return p


def run(args) -> int:
    g = Gcs(args.addr, actor=args.actor, confirmed=args.yes)
    c = args.cmd
    if c == "ls":
        for v in g.vehicles():
            print(f"{v.callsign:<4} sysid {v.sysid:<3} {v.role:<8} band {v.band_m:4.0f} m kits {v.kit_slots}")
    elif c == "telem":
        if not args.watch:
            for t in g.telemetry(args.vehicles).values():
                print(_fmt_row(t))
        else:
            for b in g.stream_telemetry(args.rate, args.vehicles):
                print("\033[2J\033[H" + time.strftime("%H:%M:%S"))
                for t in b.vehicles:
                    print(_fmt_row(t))
    elif c == "state":
        s = g.state()
        print(f"{s.state} profile={s.profile} uptime={s.uptime_s:.0f}s")
    elif c == "dump":
        print(json.dumps(g.dump(), indent=2))
    elif c == "console":
        try:
            import readline  # noqa: F401  (line editing and history for input())
        except ImportError:
            pass
        return console_cli.main(g, args.vehicle, args.lines, input, print)
    elif c in ("arm", "disarm"):
        _print_ack(getattr(g, c)(args.vehicle, args.force, wait=args.wait), args.json)
    elif c == "mode":
        _print_ack(g.set_mode(args.vehicle, args.mode.upper(), wait=args.wait), args.json)
    elif c == "takeoff":
        _print_ack(g.takeoff(args.vehicle, args.alt, wait=args.wait), args.json)
    elif c == "goto":
        _print_ack(g.goto(args.vehicle, args.lat, args.lon, args.alt, args.bypass, wait=args.wait), args.json)
    elif c == "home":
        _print_ack(g.set_home(args.vehicle, args.lat, args.lon, wait=args.wait), args.json)
    elif c in ("hold", "rtl", "land"):
        _print_ack(getattr(g, c)(args.vehicle, wait=args.wait), args.json)
    elif c == "servo":
        _print_ack(g.servo(args.vehicle, args.channel, args.pwm, wait=args.wait), args.json)
    elif c == "param":
        if args.pcmd == "get":
            print(f"{args.name} = {g.get_param(args.vehicle, args.name):g}")
        elif args.pcmd == "set":
            g.set_param(args.vehicle, args.name, args.value)
            print(f"{args.name} = {args.value:g} (verified)")
        else:
            return _param(g, args)
    elif c == "reboot":
        _print_ack(g.reboot(args.vehicle), args.json)
    elif c == "sysid":
        g.change_sysid(args.vehicle, args.sysid, args.save)
        print(f"{args.vehicle} now has sysid {args.sysid}; set it in the drone's own fleet.yaml too and restart rs_air")
    elif c == "gcs-sysid":
        if args.sysid is None:
            print(g.gcs_sysid())
        else:
            g.change_gcs_sysid(args.sysid)
            print(f"saved: restart rs_core to use sysid {args.sysid}, and set it in every drone's fleet.yaml. "
                  "Drones that were not connected still expect the old ID: rsctl events --replay 5")
    elif c == "signal":
        _signal(g, args)
    elif c == "abort":
        _print_ack(g.abort(args.land), args.json)
    elif c == "recall":
        _print_ack(g.recall_all(), args.json)
    elif c == "events":
        stream = g.subscribe(args.types, args.vehicle, args.replay, args.min_severity,
                             timeout_s=None if args.follow else 1.0)
        try:
            for e in stream:
                if args.json:
                    print(json.dumps({"seq": e.seq, "ts": e.ts_unix_ms, "type": e.type, "vehicle": e.vehicle,
                                      "message": e.message, "details": json.loads(e.details_json or "{}")}))
                else:
                    ts = time.strftime("%H:%M:%S", time.localtime(e.ts_unix_ms / 1000))
                    print(f"{ts} #{e.seq:<6} {e.type:<20} {e.vehicle:<4} {e.message}")
        except grpc.RpcError as err:
            if err.code() != grpc.StatusCode.DEADLINE_EXCEEDED:  # deadline = end of replay without --follow
                raise
    elif c == "fs":
        if args.fcmd == "inject":
            _print_ack(g.inject_failsafe(args.vehicle, args.kind, args.duration), args.json)
        else:
            _print_ack(g.clear_failsafes(args.vehicle), args.json)
    elif c == "fault":
        if args.clear:
            _print_ack(g.clear_faults(), args.json)
        else:
            _print_ack(g.inject_fault(args.vehicle, args.loss, args.delay, args.jitter, args.blackout, args.dir,
                                      args.duration), args.json)
    elif c == "cmd":
        _print_ack(g.command_long(args.vehicle, args.command, args.params, wait=args.wait), args.json)
    elif c == "add":
        kits = [tuple(int(x) for x in k.split(":", 1)) for k in args.kit]
        _print_ack(g.add_vehicle(args.callsign, args.sysid, args.role, args.udp_port, args.band, args.remote, kits),
                   args.json)
    elif c == "rm":
        _print_ack(g.remove_vehicle(args.vehicle, args.force), args.json)
    elif c == "diag":
        print(json.dumps(g.diagnostics(args.vehicle), indent=2))
    elif c == "preflight":
        return _preflight(g, args)
    elif c == "fence":
        _fence(g, args)
    elif c == "discovered":
        for d in g.discovered():
            print(f"sysid {d.sysid:<3} comp {d.compid:<3} {d.heard_on:<24} {d.endpoint:<22} "
                  f"{d.messages:>6} msgs  {d.last_seen_age_s:5.1f}s ago")
    elif c == "export":
        print(g.export_fleet(), end="")
    elif c == "goto-group":
        _print_ack(g.goto_group(args.vehicles, args.lat, args.lon, args.alt, args.spacing, args.bypass,
                                wait=args.wait), args.json)
    elif c == "board":
        b = g.board()
        print(f"auto dispatch: {'ON' if b.auto_dispatch else 'off'}")
        for t in b.targets:
            print(f"target {t.id:<4} {t.status:<10} {t.lat_deg:.7f},{t.lon_deg:.7f} sigma {t.sigma_m:.1f}m "
                  f"n={t.n_obs} task {t.task_id or '-'} {t.note}")
        for k in b.tasks:
            print(f"task {k.task_id:<4} {k.vehicle:<4} target {k.target_id:<4} {k.phase:<11} {k.reason}")
        for m in b.modules:
            line = f"rs_air {m.vehicle:<4} {m.role:<8} health 0x{m.health:02x} up {m.uptime_s}s age {m.age_s:.1f}s"
            if m.role == "survey" or m.want:
                line += f"  pipeline {'ON' if m.state & 1 else 'off'}{', running' if m.state & 2 else ''}"
                if m.want:
                    line += f"  [asked {m.want}: {'confirmed' if m.want_confirmed else f'pending, sent {m.want_attempts}x'}]"
            print(line)
    elif c == "dispatch":
        print(f"task {g.dispatch(args.vehicle, args.lat, args.lon, args.target, args.drop_alt, args.expiry)}")
    elif c == "abort-task":
        _print_ack(g.abort_delivery(args.task_id), args.json)
    elif c == "auto":
        _print_ack(g.set_auto_dispatch(args.state == "on"), args.json)
    elif c == "detection":
        _print_ack(g.set_module(args.vehicle, "survey", args.state == "on"), args.json)
    elif c == "route":
        _route(g, args)
    elif c == "loglevel":
        g.set_log_level(args.level, args.module)
        print("ok")
    return 0


def _preflight(g: Gcs, args) -> int:
    r = g.preflight(args.vehicle)
    if args.json:
        print(json.dumps({"result": r.result, "checks": [
            {"id": k.id, "label": k.label, "result": k.result, "detail": k.detail} for k in r.checks]}))
    else:
        for k in r.checks:
            print(f"{k.result:<8} {k.label:<26} {k.detail}")
        print(f"{args.vehicle}: {r.result}")
    return 1 if r.result == "FAIL" else 0


def _fence(g: Gcs, args) -> None:
    if args.gcmd == "show":
        f = g.geofence()
        print(f"ceiling {f.max_alt_m:g} m, {len(f.polygon)} corners" + ("" if f.polygon else " (no geofence)"))
        for v in f.polygon:
            print(f"{v.lat_deg:.7f},{v.lon_deg:.7f}")
    elif args.gcmd == "set":
        _print_ack(g.set_geofence(args.corners, args.alt, args.save), args.json)
    else:
        _print_ack(g.upload_geofence(args.vehicle), args.json)


def _param(g: Gcs, args) -> int:
    pc = args.pcmd
    if pc == "presets":
        print("\n".join(g.param_presets()) or "no presets saved")
        return 0
    known = g.param_list(args.vehicle, with_values=False)
    if known.state != "READY" or known.received < known.expected or pc in ("save", "save-preset", "load") or getattr(args, "read", False):
        print(f"reading parameters from {args.vehicle}...", file=sys.stderr)
        known = g.fetch_params(args.vehicle)
        if known.received < known.expected:
            print(f"warning: only {known.received} of {known.expected} arrived", file=sys.stderr)
    if pc == "list":
        for p in g.param_list(args.vehicle).params:
            if args.text.upper() in p.name:
                print(f"{p.name:<17}{p.value:.7g}")
    elif pc == "save":
        args.file.write_text(g.export_params(args.vehicle), encoding="utf-8")
        print(f"saved {args.file}")
    elif pc == "save-preset":
        _print_ack(g.save_param_preset(args.vehicle, args.name, args.overwrite), args.json)
    else:
        preset = args.source.removeprefix("preset:") if args.source.startswith("preset:") else ""
        c = g.compare_params(args.vehicle, "" if preset else Path(args.source).read_text(encoding="utf-8-sig"), preset)
        todo = [d for d in c.diffs if d.HasField("current") and (args.all or not d.unit_specific)]
        for d in c.diffs:
            now = f"{d.current:.7g}" if d.HasField("current") else "-"
            note = "" if d in todo else "  (not on this drone)" if not d.HasField("current") else "  (belongs to one airframe: skipped without --all)"
            print(f"{d.name:<17}{now:>14} -> {d.wanted:.7g}{note}")
        print(f"{c.compared} compared, {len(c.diffs)} differ")
        if pc == "load" and todo:
            failed = g.set_params(args.vehicle, {d.name: d.wanted for d in todo})
            for name, why in failed.items():
                print(f"NOT written: {name}: {why}")
            print(f"{len(todo) - len(failed)} written and verified; some take effect only after: rsctl reboot {args.vehicle}")
            return 1 if failed else 0
    return 0


def _signal(g: Gcs, args) -> None:
    if args.clear:
        _print_ack(g.clear_signal(), args.json)
        return
    s = g.signal(args.vehicle, args.band)
    if args.csv:
        print("ts_unix_ms,vehicle,lat_deg,lon_deg,alt_rel_m,distance_m,link,rssi_dbm,loss_pct,rtt_ms")
        for x in s.samples:
            if args.vehicle in ("", x.vehicle):
                rssi = f"{x.rssi_dbm:.0f}" if x.HasField("rssi_dbm") else ""
                print(f"{x.ts_unix_ms},{x.vehicle},{x.lat_deg:.7f},{x.lon_deg:.7f},{x.alt_rel_m:.1f},{x.distance_m:.1f},"
                      f"{int(x.link)},{rssi},{x.loss_pct:.1f},{f'{x.rtt_ms:.0f}' if x.rtt_ms >= 0 else ''}")
        return
    if not s.bands:
        print("no samples yet: a drone needs a GPS position and a link")
    for b in s.bands:
        rssi = f"{b.rssi_avg_dbm:4.0f} dBm (worst {b.rssi_min_dbm:.0f})" if b.HasField("rssi_avg_dbm") else "Wi-Fi level not reported"
        rtt = f"{b.rtt_avg_ms:.0f} ms" if b.rtt_avg_ms >= 0 else "?"
        print(f"{b.from_m:5.0f}-{b.to_m:<5.0f} m  {rssi:<26} loss {b.loss_avg_pct:4.1f}%  rtt {rtt:<8} {b.samples} samples"
              + (f"  LINK LOST x{b.link_losses}" if b.link_losses else ""))


def _route(g: Gcs, args) -> None:
    rc = args.rcmd
    if rc == "start":
        rid = g.follow_route(args.vehicle, args.waypoints, args.end, args.acceptance, args.leg_timeout, "rsctl")
        print(f"route {rid}")
    elif rc == "ls":
        for r in g.routes_list():
            dist = f"{r.distance_to_next_m:6.1f} m" if r.distance_to_next_m >= 0 else "     - "
            print(f"route {r.route_id:<4} {r.vehicle:<4} {r.state:<8} wp {min(r.current + 1, len(r.waypoints))}/"
                  f"{len(r.waypoints)} next {dist}  {r.source:<12} {r.reason}")
    else:
        call = {"pause": g.pause_route, "resume": g.resume_route, "cancel": g.cancel_route}[rc]
        _print_ack(call(args.route_id), args.json)


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except CommandRejected as e:
        print(f"rejected: {e}", file=sys.stderr)
        return 3
    except OutcomeTimeout as e:
        print(f"timeout: {e}", file=sys.stderr)
        return 4
    except OSError as e:  # after OutcomeTimeout, which is one: a parameter file that cannot be read or written
        print(f"error: {e}", file=sys.stderr)
        return 2
    except grpc.RpcError as e:
        print(f"rs_core unreachable at {args.addr}: {e.code().name}: {e.details()}", file=sys.stderr)
        return 5
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
