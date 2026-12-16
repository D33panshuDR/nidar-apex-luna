"""The drone's LoRa node with mission frames (ADR 0006): GOTO, TASK, TARGET_ACK in; REPORT, TASK_STATUS out."""
import pytest
from fake_fc import FakeFc
from rs_air.fc.base import FcMode
from rs_air.lora.frames import (
    Ack,
    Beacon,
    Cmd,
    CmdResult,
    Goto,
    Report,
    StatusPos,
    TargetAck,
    Task,
    TaskStatus,
)
from rs_air.lora.node import LoraNode, ReportOffer
from rs_common.geo import EN
from rs_common.protocol import DeliveryPhase
from test_lora_node import FakeRadio

KEY = bytes(range(16))
SEEN_AT = EN(48.3, -12.5)


@pytest.fixture
def fc() -> FakeFc:
    f = FakeFc()
    f.set(armed=True, mode=FcMode.GUIDED, pos=EN(10.0, -20.0), alt_m=12.0, batt_pct=80, landed=False)
    return f


@pytest.fixture
def radio() -> FakeRadio:
    return FakeRadio()


@pytest.fixture
def node(fc: FakeFc, radio: FakeRadio) -> LoraNode:
    return LoraNode(sysid=11, slot=0, key=KEY, radio=radio, fc=fc, beacon_timeout_s=12.0)


def slots(node: LoraNode, radio: FakeRadio, n: int, start: float = 0.0) -> None:
    """n cycles of 2 s: a beacon, then this drone's slot (slot 0 opens 0.5 s after the beacon).

    Beacon seqs grow with ``start`` so later calls are not taken for replays.
    """
    for i in range(n):
        t = start + 2.0 * i
        radio.push(Beacon(10 + int(start) * 5 + i, True, 250, 500, 1))
        node.tick(t, ip_ok=False)
        node.tick(t + 0.5, ip_ok=False)


def report(seq: int = 300, track: int = 4, observed_s: float = 0.0, pos: EN = SEEN_AT) -> ReportOffer:
    return ReportOffer(seq, track, pos, 1.2, 87, 14, 2, observed_s)


def test_goto_flies_the_fc_to_the_position(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Goto(5, 11, 42, 30.0, -40.0, 25.0))

    node.tick(0.0, ip_ok=False)

    assert fc.gotos() == [("goto", EN(30.0, -40.0), 25.0)]


def test_goto_is_acked_with_its_cmd_id(node: LoraNode, radio: FakeRadio) -> None:
    radio.push(Goto(5, 11, 42, 30.0, -40.0, 25.0))
    node.tick(0.0, ip_ok=False)

    slots(node, radio, 1, start=0.1)

    ack = radio.frames()[0]
    assert isinstance(ack, Ack)
    assert (ack.cmd, ack.result, ack.cmd_id) == (Cmd.GOTO, CmdResult.OK, 42)


def test_goto_outside_guided_is_refused_without_moving(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    fc.set(mode=FcMode.LOITER)
    radio.push(Goto(5, 11, 42, 30.0, -40.0, 25.0))
    node.tick(0.0, ip_ok=False)

    slots(node, radio, 1, start=0.1)

    assert fc.gotos() == []
    assert radio.frames()[0].result == CmdResult.FAILED  # type: ignore[union-attr]


def test_task_for_this_drone_goes_to_the_agent(node: LoraNode, radio: FakeRadio) -> None:
    got: list[Task] = []
    node.on_task = got.append
    task = Task(5, 11, False, 513, 9, -40.2, 77.7, 8.0, 120)
    radio.push(task)

    node.tick(0.0, ip_ok=False)

    assert got == [task]


def test_task_for_another_drone_is_ignored(node: LoraNode, radio: FakeRadio) -> None:
    got: list[Task] = []
    node.on_task = got.append
    radio.push(Task(5, 12, False, 513, 9, 0.0, 0.0, 8.0, 0))

    node.tick(0.0, ip_ok=False)

    assert got == []


def test_target_ack_goes_to_the_agent(node: LoraNode, radio: FakeRadio) -> None:
    got: list[TargetAck] = []
    node.on_target_ack = got.append
    radio.push(TargetAck(5, 11, 300, 4, 1, 0))

    node.tick(0.0, ip_ok=False)

    assert [a.report_seq for a in got] == [300]


def test_report_and_status_take_turns(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report())

    slots(node, radio, 3)

    assert [type(f) for f in radio.frames()] == [StatusPos, Report, type(radio.frames()[2])]
    assert not isinstance(radio.frames()[2], Report)


def test_report_carries_position_and_its_age(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report(observed_s=-2.5))  # sent in the second slot, at 2.5 s

    slots(node, radio, 2)

    r = radio.frames()[1]
    assert isinstance(r, Report)
    assert (r.report_seq, r.track_id, r.east_m, r.north_m, r.age_s) == (300, 4, 48.3, -12.5, 5)


def test_newer_report_of_a_track_replaces_the_queued_one(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report(seq=300))
    node.offer_report(report(seq=301))

    slots(node, radio, 4)

    assert [f.report_seq for f in radio.frames() if isinstance(f, Report)] == [301]


def test_acknowledged_report_is_not_sent(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report(seq=300))

    node.report_acked(300)
    slots(node, radio, 2)

    assert not any(isinstance(f, Report) for f in radio.frames())


def test_report_outside_the_decimetre_range_stays_on_ip(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report(pos=EN(4000.0, 0.0)))

    slots(node, radio, 2)

    assert not any(isinstance(f, Report) for f in radio.frames())


def test_task_status_goes_before_queued_reports(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_report(report())
    node.offer_task_status(513, 6, 0, 1, now=0.0)

    slots(node, radio, 2)

    ts = radio.frames()[1]
    assert isinstance(ts, TaskStatus)
    assert (ts.task_id, ts.phase, ts.kits) == (513, 6, 1)


def test_unchanged_task_status_is_not_sent_again_soon(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_task_status(513, 6, 0, 1, now=0.0)
    slots(node, radio, 2)

    node.offer_task_status(513, 6, 0, 1, now=4.0)
    slots(node, radio, 2, start=4.0)

    assert sum(isinstance(f, TaskStatus) for f in radio.frames()) == 1


def test_unchanged_task_status_is_repeated_after_ten_seconds(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_task_status(513, 6, 0, 1, now=0.0)
    slots(node, radio, 2)

    node.offer_task_status(513, 6, 0, 1, now=13.0)  # first sent in the second slot, at 2.5 s
    slots(node, radio, 2, start=13.0)

    assert sum(isinstance(f, TaskStatus) for f in radio.frames()) == 2


def test_changed_task_status_is_sent_at_once(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_task_status(513, 6, 0, 1, now=0.0)
    slots(node, radio, 2)

    node.offer_task_status(513, 7, 0, 0, now=4.0)
    slots(node, radio, 2, start=4.0)

    assert [f.phase for f in radio.frames() if isinstance(f, TaskStatus)] == [6, 7]


def test_released_phase_is_not_lost_to_a_quick_next_phase(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_task_status(1, int(DeliveryPhase.RELEASED), 0, 0, now=0.0)
    node.offer_task_status(1, int(DeliveryPhase.CLIMBING), 0, 0, now=0.1)
    node.offer_task_status(1, int(DeliveryPhase.RETURNING), 0, 0, now=0.2)

    slots(node, radio, 4)

    sent = [DeliveryPhase(f.phase) for f in radio.frames() if isinstance(f, TaskStatus)]
    assert sent == [DeliveryPhase.RELEASED, DeliveryPhase.RETURNING]


def test_passing_phase_is_replaced_by_the_next_before_it_is_sent(node: LoraNode, radio: FakeRadio) -> None:
    node.offer_task_status(1, int(DeliveryPhase.TAKEOFF), 0, 0, now=0.0)
    node.offer_task_status(1, int(DeliveryPhase.TRANSIT), 0, 0, now=0.1)

    slots(node, radio, 4)

    assert [DeliveryPhase(f.phase) for f in radio.frames() if isinstance(f, TaskStatus)] == [DeliveryPhase.TRANSIT]
