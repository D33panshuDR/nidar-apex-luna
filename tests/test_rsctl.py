"""rsctl argument parsing and client wiring (no rs_core needed)."""
import argparse

import pytest
from rsctl.__main__ import build_parser, main, parse_corner, parse_waypoint


def test_parse_common_commands():
    p = build_parser()
    a = p.parse_args(["-y", "takeoff", "D1", "12", "--wait"])
    assert (a.cmd, a.vehicle, a.alt, a.wait, a.yes) == ("takeoff", "D1", 12.0, True, True)
    a = p.parse_args(["fault", "D2", "--loss", "40", "--for", "10", "--dir", "uplink_only"])
    assert (a.vehicle, a.loss, a.duration, a.dir) == ("D2", 40.0, 10.0, "uplink_only")
    a = p.parse_args(["rtl"])
    assert a.vehicle == "all"
    a = p.parse_args(["fs", "inject", "D1", "gps_loss"])
    assert a.kind == "gps_loss" and a.duration == 30


def test_generated_protos_importable():
    from rs.v1 import common_pb2, dev_pb2

    assert common_pb2.EC_CONFIG == 17
    assert dev_pb2.FailsafeKind.Value("GPS_LOSS") == 4


def test_route_start_parses_waypoints_after_double_dash():
    a = build_parser().parse_args(["route", "start", "S1", "--end", "rtl", "--", "-35.363,149.165", "-35.3635,149.1655,25,3"])

    assert (a.cmd, a.rcmd, a.vehicle, a.end) == ("route", "start", "S1", "rtl")
    assert [(w.lat_deg, w.lon_deg, w.alt_rel_m, w.hold_s) for w in a.waypoints] == [
        (-35.363, 149.165, 0.0, 0.0), (-35.3635, 149.1655, 25.0, 3.0)]


@pytest.mark.parametrize("bad", ["-35.3", "a,b", "1,2,3,4,5", "95,10", "1,2,-5", "1,2,10,-1"])
def test_parse_waypoint_rejects_malformed_or_out_of_range(bad):
    with pytest.raises(argparse.ArgumentTypeError):
        parse_waypoint(bad)


def test_fence_and_preflight_arguments():
    a = build_parser().parse_args(["fence", "set", "--alt", "45", "--save", "--", "-35.1,149.1", "-35.1,149.2", "-35.2,149.2"])

    assert (a.cmd, a.gcmd, a.alt, a.save) == ("fence", "set", 45.0, True)
    assert a.corners == [(-35.1, 149.1), (-35.1, 149.2), (-35.2, 149.2)]
    assert build_parser().parse_args(["preflight", "D1"]).vehicle == "D1"


@pytest.mark.parametrize("bad", ["-35.3", "a,b", "1,2,3", "95,10", "1,200"])
def test_parse_corner_rejects_malformed_or_out_of_range(bad):
    with pytest.raises(argparse.ArgumentTypeError):
        parse_corner(bad)


@pytest.mark.parametrize(("result", "code"), [("PASS", 0), ("WARN", 0), ("FAIL", 1)])
def test_preflight_exit_code_tells_scripts_not_to_fly(monkeypatch, capsys, result, code):
    from rs.v1 import fleet_pb2

    check = fleet_pb2.PreflightCheck(id="uplink", label="Commands reach the drone", result=result, detail="why")
    report = fleet_pb2.PreflightReport(ok=True, result=result, checks=[check])
    monkeypatch.setattr("rsctl.client.Gcs.preflight", lambda self, v: report)

    assert main(["preflight", "D1"]) == code
    assert "why" in capsys.readouterr().out
