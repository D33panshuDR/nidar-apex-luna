"""The GCS Start/Stop of the survey pipeline, and what must survive a network loss: supervisor, agent, reports."""
from pathlib import Path

from fake_fc import FakeFc, ground_state
from rs_air.agent import Agent
from rs_air.delivery.hardware import make_delivery_hardware
from rs_air.geotag.pipeline_supervisor import (
    HEALTHY_AFTER_S,
    RETRY_MAX_S,
    RETRY_MIN_S,
    STOP_GRACE_S,
    PipelineSupervisor,
    PopenProcess,
    pipeline_command,
)
from rs_air.geotag.survey import MAX_RESENDS_PER_STEP, RETRY_S, SurveyBehaviour
from rs_air.geotag.tracker import FrameDetection
from rs_air.store import StateStore
from rs_common.config import AirConfig, FleetVehicle, KitSlot, SurveyConfig
from rs_common.geo import EN, LatLon, LocalFrame
from rs_common.protocol import ModuleId, SurveyState, new_mavlink

FRAME = LocalFrame(LatLon(-35.363262, 149.165237))
SCOUT = FleetVehicle(callsign="S1", sysid=1, role="scout", udp_port=14551, band_m=30)
DELIVERY = FleetVehicle(callsign="D1", sysid=11, role="delivery", udp_port=14561, band_m=14,
                        kits=(KitSlot(slot=0, servo_channel=9),))


class FakeProc:
    def __init__(self, ignores_sigint: bool = False) -> None:
        self.code: int | None = None
        self.interrupted = False
        self.killed = False
        self.ignores_sigint = ignores_sigint

    def poll(self) -> int | None:
        return self.code

    def interrupt(self) -> None:
        self.interrupted = True
        if not self.ignores_sigint:
            self.code = 0

    def kill(self) -> None:
        self.killed = True
        self.code = -9


class Factory:
    def __init__(self, **kw) -> None:
        self.kw = kw
        self.made: list[FakeProc] = []
        self.fail = False

    def __call__(self) -> FakeProc:
        if self.fail:
            raise OSError("no such file")
        p = FakeProc(**self.kw)
        self.made.append(p)
        return p


# ---------------------------------------------------------------- supervisor
def test_starts_in_the_off_state_and_starts_nothing_until_commanded():
    f = Factory()
    sup = PipelineSupervisor(f)

    sup.tick(0.0)
    sup.tick(100.0)

    assert f.made == [] and not sup.wanted and sup.state() == 0


def test_start_runs_the_pipeline_and_the_state_reports_it():
    f = Factory()
    sup = PipelineSupervisor(f)

    sup.set_wanted(True, 0.0)
    sup.tick(0.0)

    assert len(f.made) == 1
    assert sup.state() == SurveyState.ON | SurveyState.RUNNING


def test_commands_are_idempotent():
    f = Factory()
    sup = PipelineSupervisor(f)

    for t in (0.0, 1.0, 2.0, 3.0):  # the GCS re-sends the command every second until it sees the state
        sup.set_wanted(True, t)
        sup.tick(t)

    assert len(f.made) == 1


def test_stop_interrupts_gracefully_without_waiting():
    f = Factory()
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)

    sup.set_wanted(False, 5.0)
    sup.tick(5.0)

    assert f.made[0].interrupted and not f.made[0].killed
    assert sup.state() == 0 or sup.state() == SurveyState.RUNNING  # never ON after Stop


def test_stop_reports_off_at_once_and_not_running_once_the_process_is_gone():
    f = Factory(ignores_sigint=True)
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)

    sup.set_wanted(False, 5.0)
    sup.tick(5.0)

    assert not (sup.state() & SurveyState.ON) and not (sup.state() & SurveyState.RUNNING)  # stopping: not running


def test_a_pipeline_that_ignores_sigint_is_killed_after_the_grace_period():
    f = Factory(ignores_sigint=True)
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)
    sup.set_wanted(False, 5.0)
    sup.tick(5.0)

    sup.tick(5.0 + STOP_GRACE_S - 0.1)
    assert not f.made[0].killed
    sup.tick(5.0 + STOP_GRACE_S)

    assert f.made[0].killed
    sup.tick(20.0)
    assert sup.proc is None and len(f.made) == 1  # not restarted: it is no longer wanted


def test_a_crashed_pipeline_is_restarted_with_growing_back_off_while_wanted():
    f = Factory()
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)

    f.made[0].code = 1                       # crash
    sup.tick(1.0)
    sup.tick(1.0 + RETRY_MIN_S - 0.1)
    assert len(f.made) == 1                  # waiting for the back-off
    sup.tick(1.0 + RETRY_MIN_S)
    assert len(f.made) == 2
    f.made[1].code = 1                       # crashes again at once
    t = 1.0 + RETRY_MIN_S
    sup.tick(t)
    sup.tick(t + RETRY_MIN_S)                # the back-off doubled: not yet
    assert len(f.made) == 2
    sup.tick(t + 2 * RETRY_MIN_S)
    assert len(f.made) == 3 and sup.restarts == 2


def test_back_off_is_capped_and_resets_after_a_healthy_run():
    f = Factory()
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    t = 0.0
    sup.tick(t)
    for _ in range(8):                       # crash again and again
        f.made[-1].code = 1
        sup.tick(t)
        t += RETRY_MAX_S + 1
        sup.tick(t)
    assert sup.backoff <= RETRY_MAX_S
    sup.tick(t + HEALTHY_AFTER_S + 1)        # it has been running well for a while

    assert sup.backoff == RETRY_MIN_S


def test_a_missing_script_does_not_crash_the_agent_loop():
    f = Factory()
    f.fail = True
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)

    sup.tick(0.0)

    assert sup.proc is None and sup.wanted


def test_restart_of_rs_air_means_the_starting_state():
    """Nothing is persisted: a new supervisor (a rebooted Jetson, a restarted rs_air) is off."""
    f = Factory()
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)

    again = PipelineSupervisor(Factory())
    again.tick(10.0)

    assert not again.wanted and again.proc is None and again.state() == 0


# ---------------------------------------------------------------- agent
class Clock:
    t = 0.0

    def __call__(self) -> float:
        return self.t


class FakeLink:
    def __init__(self) -> None:
        self.sent: list = []
        self.handlers: list = []
        self.last_gcs_rx = float("-inf")

    def send(self, msg) -> None:
        self.sent.append(msg)

    def on_gcs_message(self, handler) -> None:
        self.handlers.append(handler)

    def deliver(self, msg) -> None:
        decoded = new_mavlink(1).parse_buffer(msg.pack(new_mavlink(255, 190)))[0]
        for h in self.handlers:
            h(decoded)

    def types(self) -> list[str]:
        return [m.get_type() for m in self.sent]


def make_agent(vehicle=SCOUT, supervised=True):
    fc, link, clock, f = FakeFc(), FakeLink(), Clock(), Factory()
    sup = PipelineSupervisor(f) if supervised else None
    cfg = AirConfig()
    agent = Agent(vehicle, cfg, FRAME, fc, link, StateStore(None), clock, lambda: 0.0,
                  frame_source=_Src() if vehicle.role == "scout" else None, survey_supervisor=sup,
                  hardware=make_delivery_hardware(cfg.delivery, vehicle.kits, fc) if vehicle.role == "delivery" else None)
    return agent, link, clock, f, sup


class _Src:
    ok = True

    def __call__(self, pose):
        return []


def command(enable: int, seq: int = 1, target: int = 1, module: int = ModuleId.SURVEY_PIPELINE):
    return new_mavlink(255, 190).rs_module_command_encode(seq, target, module, enable)


def last_state(link) -> int:
    return [m for m in link.sent if m.get_type() == "RS_MODULE_STATUS"][-1].state


def test_agent_starts_the_pipeline_on_command_and_reports_the_state():
    agent, link, clock, f, _ = make_agent()
    agent.tick()
    assert last_state(link) == 0                      # the starting state

    link.deliver(command(1))
    clock.t = 1.0
    agent.tick()
    clock.t = 2.5                                      # next 1 Hz status
    agent.tick()

    assert len(f.made) == 1
    assert last_state(link) == SurveyState.ON | SurveyState.RUNNING


def test_agent_stops_the_pipeline_on_command():
    agent, link, clock, f, _ = make_agent()
    link.deliver(command(1))
    agent.tick()

    link.deliver(command(0, seq=2))
    clock.t = 1.0
    agent.tick()
    clock.t = 2.5
    agent.tick()

    assert f.made[0].interrupted
    assert last_state(link) == 0


def test_agent_ignores_a_command_for_another_drone_and_for_another_module():
    agent, link, _clock, f, _ = make_agent()

    link.deliver(command(1, target=2))
    link.deliver(command(1, module=9))
    agent.tick()

    assert f.made == []


def test_a_delivery_drone_ignores_the_survey_command():
    agent, link, _clock, f, _ = make_agent(vehicle=DELIVERY, supervised=False)

    link.deliver(command(1, target=11))
    agent.tick()

    assert f.made == []


def test_an_unsupervised_scout_says_so_instead_of_crashing(caplog):
    import logging
    agent, link, _clock, _f, _ = make_agent(supervised=False)

    with caplog.at_level(logging.WARNING, logger="rs_air.agent"):
        link.deliver(command(1))
        agent.tick()

    assert any("not supervised" in r.getMessage() for r in caplog.records)


def test_the_pipeline_keeps_running_while_the_gcs_is_silent_for_an_hour():
    """The network is the GCS's concern: the supervisor never looks at the link."""
    agent, link, clock, f, sup = make_agent()
    link.deliver(command(1))
    agent.tick()

    link.last_gcs_rx = float("-inf")                   # no GCS for the whole hour
    for minute in range(1, 61):
        clock.t = minute * 60.0
        agent.tick()

    assert len(f.made) == 1 and not f.made[0].interrupted and not f.made[0].killed
    assert sup is not None and sup.running


def test_a_repeated_command_after_the_network_returns_changes_nothing():
    agent, link, _clock, f, _ = make_agent()
    link.deliver(command(1))
    agent.tick()

    for seq in range(2, 8):                            # the GCS was re-sending while it did not see our status
        link.deliver(command(1, seq=seq))
        agent.tick()

    assert len(f.made) == 1


# ---------------------------------------------------------------- reports survive a network loss
class FixedSource:
    ok = True

    def __init__(self, dets) -> None:
        self.dets = dets

    def __call__(self, pose):
        return list(self.dets)


def airborne():
    return FakeFc(ground_state(armed=True, alt_m=30.0, connected=True))


def test_a_report_is_never_given_up_and_goes_out_when_the_gcs_is_heard_again():
    reports, heard = [], [False]
    s = SurveyBehaviour(AirConfig(), FRAME, FixedSource([FrameDetection(EN(0, 0), 1.0, 0.95)]), reports.append,
                        unix_time=lambda: 0.0, gcs_ok=lambda: heard[0])
    fc = airborne()
    s.step(fc.state(), 0.0)
    s.source = FixedSource([])
    first = len(reports)

    for t in range(1, 3600, 5):                        # an hour without the GCS
        s.step(fc.state(), float(t))
    assert len(reports) == first                       # nothing sent while the GCS is not heard
    assert len(s.pending) == 1                         # and nothing given up

    heard[0] = True
    s.step(fc.state(), 3601.0)

    assert len(reports) == first + 1
    s.on_ack(reports[-1].report_seq, target_id=4, state=1)
    assert s.pending == {}


def test_the_backlog_is_sent_slowly_when_the_link_returns():
    reports, heard = [], [False]
    s = SurveyBehaviour(AirConfig(), FRAME, FixedSource([]), reports.append, unix_time=lambda: 0.0,
                        gcs_ok=lambda: heard[0])
    from rs_air.geotag.survey import TargetReport, _Pending
    for i in range(40):
        r = TargetReport(i + 1, i + 1, LatLon(-35.36, 149.16), 1.0, 0.9, 5, 1, 0.0)
        s.pending[r.report_seq] = _Pending(r, sent_at=0.0, tries=1)
    fc = airborne()

    heard[0] = True
    s.step(fc.state(), 100.0)

    assert len(reports) == MAX_RESENDS_PER_STEP        # a burst of 40 would flood the returning link
    s.step(fc.state(), 100.0 + RETRY_S / 4)            # the rest follow on the next steps
    assert len(reports) == 2 * MAX_RESENDS_PER_STEP


# ---------------------------------------------------------------- real process + command line
def test_pipeline_command_passes_the_stream_destination_and_options():
    cfg = SurveyConfig(supervise_pipeline=True, pipeline_engine="leaf-n-512x288",
                       pipeline_args=("--cam-device", "/dev/video0"), pipeline_stream_opts=("--stream-fps", "5"))

    cmd, env = pipeline_command(cfg, Path("/repo"), "10.0.0.1:5601")

    assert cmd == ["/repo/uav/edge/run_live.sh", "0", "leaf-n-512x288", "--cam-device", "/dev/video0"]
    assert env["STREAM"] == "10.0.0.1:5601" and env["STREAM_OPTS"] == "--stream-fps 5"
    assert env["PUBLISH"] == cfg.pipeline_listen and env["MAV_DEV"] == ""


def test_pipeline_command_without_video_sends_none():
    _cmd, env = pipeline_command(SurveyConfig(pipeline_stream=False), Path("/repo"), "10.0.0.1:5601")

    assert env["STREAM"] == ""


def _child(tmp_path, body: str) -> PopenProcess:
    import sys
    script = tmp_path / "child.py"
    script.write_text(body)
    return PopenProcess([sys.executable, str(script)], tmp_path, {"PATH": "/usr/bin:/bin"}, tmp_path / "log.txt")


def _wait(p: PopenProcess, secs: float) -> int | None:
    import time
    end = time.time() + secs
    while time.time() < end:
        code = p.poll()
        if code is not None:
            return code
        time.sleep(0.05)
    return p.poll()


def test_a_real_child_stops_gracefully_on_sigint(tmp_path):
    p = _child(tmp_path, "import signal, sys, time\nsignal.signal(signal.SIGINT, lambda *a: sys.exit(0))\n"
                         "time.sleep(60)\n")
    import time
    time.sleep(0.5)
    assert p.poll() is None

    p.interrupt()

    assert _wait(p, 5) == 0


def test_a_real_child_that_ignores_sigint_can_be_killed(tmp_path):
    p = _child(tmp_path, "import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\ntime.sleep(60)\n")
    import time
    time.sleep(0.5)

    p.interrupt()
    time.sleep(0.3)
    assert p.poll() is None
    p.kill()

    assert p.poll() == -9


def test_state_bits_are_the_documented_ones():
    assert SurveyState.ON == 1 and SurveyState.RUNNING == 2


# ---------------------------------------------------------------- audit: loopholes found and closed
def test_start_pressed_while_a_hung_pipeline_is_being_stopped_still_kills_it():
    f = Factory(ignores_sigint=True)
    sup = PipelineSupervisor(f)
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)
    sup.set_wanted(False, 1.0)
    sup.tick(1.0)                       # SIGINT, ignored
    sup.set_wanted(True, 2.0)           # the operator changes their mind
    sup.tick(2.0)

    sup.tick(1.0 + STOP_GRACE_S)

    assert f.made[0].killed
    sup.tick(2.0 + STOP_GRACE_S)        # sees the exit
    sup.tick(3.0 + STOP_GRACE_S)
    assert len(f.made) == 2             # and it starts again


def test_a_running_but_silent_pipeline_is_restarted():
    from rs_air.geotag.pipeline_supervisor import SILENT_RESTART_S
    f = Factory()
    alive = {"v": True}
    sup = PipelineSupervisor(f, alive=lambda: alive["v"])
    sup.set_wanted(True, 0.0)
    sup.tick(0.0)
    alive["v"] = False
    sup.tick(10.0)
    sup.tick(10.0 + SILENT_RESTART_S - 1)
    assert not f.made[0].interrupted

    sup.tick(10.0 + SILENT_RESTART_S)
    assert f.made[0].interrupted
    sup.tick(11.0 + SILENT_RESTART_S)   # it exited on SIGINT
    sup.tick(12.0 + SILENT_RESTART_S)

    assert len(f.made) == 2 and sup.wanted


def test_a_pipeline_that_sends_frames_is_never_restarted():
    f = Factory()
    sup = PipelineSupervisor(f, alive=lambda: True)
    sup.set_wanted(True, 0.0)
    for t in range(0, 600, 5):
        sup.tick(float(t))

    assert len(f.made) == 1 and not f.made[0].interrupted


def test_report_numbers_do_not_restart_from_the_same_value_after_a_restart():
    """The GCS drops a (scout, report_seq) it has seen: a restarted rs_air must not count from 1 again."""
    starts = {SurveyBehaviour(AirConfig(), FRAME, None, lambda r: None, lambda: 0.0)._seq for _ in range(20)}

    assert len(starts) > 15 and min(starts) >= 1
