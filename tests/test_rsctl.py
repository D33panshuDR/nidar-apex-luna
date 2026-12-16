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


def test_detection_command_parses_and_the_client_builds_the_module_request():
    a = build_parser().parse_args(["detection", "S1", "on"])
    assert (a.cmd, a.vehicle, a.state) == ("detection", "S1", "on")
    with pytest.raises(SystemExit):
        build_parser().parse_args(["detection", "S1", "maybe"])
    from rs.v1 import targets_pb2

    r = targets_pb2.SetModuleRequest(vehicle="S1", module="survey", enable=True)
    assert (r.vehicle, r.module, r.enable) == ("S1", "survey", True)
    m = targets_pb2.ModuleStatus(want="on", want_confirmed=False, want_attempts=3)
    assert (m.want, m.want_confirmed, m.want_attempts) == ("on", False, 3)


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


def test_home_is_sent_at_full_precision(monkeypatch):
    from rs.v1 import common_pb2

    sent = []
    monkeypatch.setattr("rsctl.client.Gcs._command", lambda self, what, call, req, wait, wait_s: sent.append(req) or common_pb2.CommandAck(accepted=True))

    assert main(["-y", "home", "D1", "23.2917001", "77.2735003"]) == 0

    r = sent[0]
    assert (r.vehicle.vehicle, r.lat_deg, r.lon_deg, r.confirmed) == ("D1", 23.2917001, 77.2735003, True)


def test_param_sysid_and_signal_arguments():
    p = build_parser()
    a = p.parse_args(["param", "diff", "D1", "preset:scout-good"])
    assert (a.pcmd, a.vehicle, a.source, a.all) == ("diff", "D1", "preset:scout-good", False)
    a = p.parse_args(["-y", "sysid", "D1", "21", "--save"])
    assert (a.vehicle, a.sysid, a.save, a.yes) == ("D1", 21, True, True)
    assert p.parse_args(["gcs-sysid"]).sysid is None
    a = p.parse_args(["signal", "--band", "50"])
    assert (a.vehicle, a.band, a.csv) == ("", 50.0, False)


@pytest.mark.parametrize(("extra", "written"), [([], {"RTL_ALT": 2000.0}), (["--all"], {"RTL_ALT": 2000.0, "COMPASS_OFS_X": 9.0})])
def test_param_load_skips_what_belongs_to_one_airframe(monkeypatch, capsys, tmp_path, extra, written):
    from rs.v1 import vehicle_pb2

    ready = vehicle_pb2.ParamList(ok=True, state="READY", received=3, expected=3)
    diffs = [vehicle_pb2.ParamDiff(name="COMPASS_OFS_X", current=4, wanted=9, unit_specific=True),
             vehicle_pb2.ParamDiff(name="NOPE", wanted=1),
             vehicle_pb2.ParamDiff(name="RTL_ALT", current=1500, wanted=2000)]
    sent = {}
    monkeypatch.setattr("rsctl.client.Gcs.param_list", lambda self, v, with_values=True: ready)
    monkeypatch.setattr("rsctl.client.Gcs.fetch_params", lambda self, v: ready)
    monkeypatch.setattr("rsctl.client.Gcs.compare_params",
                        lambda self, v, text, preset: vehicle_pb2.ParamComparison(ok=True, diffs=diffs, compared=4))
    monkeypatch.setattr("rsctl.client.Gcs.set_params", lambda self, v, values: sent.update(values) or {})
    f = tmp_path / "x.param"
    f.write_text("RTL_ALT,2000\n")

    assert main(["-y", "param", "load", "D1", str(f), *extra]) == 0

    assert sent == written
    assert "NOPE" in capsys.readouterr().out


def test_param_file_that_does_not_exist_is_a_plain_error(monkeypatch, capsys):
    from rs.v1 import vehicle_pb2

    ready = vehicle_pb2.ParamList(ok=True, state="READY", received=3, expected=3)
    monkeypatch.setattr("rsctl.client.Gcs.param_list", lambda self, v, with_values=True: ready)

    assert main(["param", "diff", "D1", "/no/such.param"]) == 2
    assert "/no/such.param" in capsys.readouterr().err
