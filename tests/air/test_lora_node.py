"""The drone's LoRa node: slots after GCS beacons, command execution and ACKs, alerts, replay protection."""
import pytest
from fake_fc import FakeFc
from rs_air.fc.base import FcMode
from rs_air.lora.frames import (
    Ack,
    Alert,
    AlertCode,
    Beacon,
    Cmd,
    CmdResult,
    Command,
    DroneFlags,
    StatusAux,
    StatusPos,
    decode,
    encode,
    open_sealed,
    seal,
)
from rs_air.lora.node import LoraNode, PayloadInfo
from rs_air.lora.radio import RxFrame
from rs_common.geo import EN

KEY = bytes(range(16))
BEACON = Beacon(seq=1, app_ok=True, slot_ms=250, window_ms=500, n_slots=4)  # slot 2 opens 1.0 s after it


class FakeRadio:
    def __init__(self) -> None:
        self.inbox: list[RxFrame] = []
        self.sent: list[bytes] = []
        self.send_ok = True

    def push(self, frame: object, key: bytes = KEY) -> None:
        self.inbox.append(RxFrame(seal(key, encode(frame)), None))  # type: ignore[arg-type]

    def send(self, data: bytes) -> bool:
        self.sent.append(data)
        return self.send_ok

    def receive(self) -> list[RxFrame]:
        out, self.inbox = self.inbox, []
        return out

    def close(self) -> None: ...

    def frames(self) -> list[object]:
        return [decode(open_sealed(KEY, d)) for d in self.sent]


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
    return LoraNode(sysid=11, slot=2, key=KEY, radio=radio, fc=fc, beacon_timeout_s=8.0)


def beacon_then(node: LoraNode, radio: FakeRadio, t: float, seq: int = 1) -> None:
    radio.push(Beacon(seq, True, 250, 500, 4))
    node.tick(t, ip_ok=False)


def test_node_without_beacon_never_transmits(node: LoraNode, radio: FakeRadio) -> None:
    node.tick(0.0, ip_ok=True)
    node.tick(5.0, ip_ok=True)

    assert radio.sent == []


def test_node_transmits_once_in_its_slot_after_a_beacon(node: LoraNode, radio: FakeRadio) -> None:
    beacon_then(node, radio, 0.0)

    node.tick(0.99, ip_ok=False)
    before = len(radio.sent)
    node.tick(1.0, ip_ok=False)
    node.tick(1.5, ip_ok=False)

    assert (before, len(radio.sent)) == (0, 1)


def test_first_status_carries_position_battery_mode_and_flags(node: LoraNode, radio: FakeRadio) -> None:
    beacon_then(node, radio, 0.0)

    node.tick(1.0, ip_ok=True)

    f = radio.frames()[0]
    assert isinstance(f, StatusPos)
    assert (f.state.sysid, f.state.mode, f.battery_pct, f.east_m, f.north_m) == (11, 4, 80, 10.0, -20.0)
    assert f.state.flags == DroneFlags.ARMED | DroneFlags.IP_OK | DroneFlags.FC_OK


def test_status_alternates_position_and_aux(node: LoraNode, radio: FakeRadio) -> None:
    beacon_then(node, radio, 0.0, seq=1)
    node.tick(1.0, ip_ok=False)
    beacon_then(node, radio, 2.0, seq=2)

    node.tick(3.0, ip_ok=False, payload=PayloadInfo(phase=3, kits=0b01))

    aux = radio.frames()[1]
    assert isinstance(aux, StatusAux)
    assert (aux.alt_m, aux.gps_fix, aux.phase, aux.kits) == (12.0, 3, 3, 1)


def test_sender_seq_increases_per_frame(node: LoraNode, radio: FakeRadio) -> None:
    beacon_then(node, radio, 0.0, seq=1)
    node.tick(1.0, ip_ok=False)
    beacon_then(node, radio, 2.0, seq=2)
    node.tick(3.0, ip_ok=False)

    seqs = [f.state.seq for f in radio.frames()]  # type: ignore[attr-defined]

    assert seqs == [1, 2]


@pytest.mark.parametrize(("cmd", "mode"), [(Cmd.RTL, FcMode.RTL), (Cmd.LAND, FcMode.LAND), (Cmd.HOLD, FcMode.BRAKE)])
def test_command_sets_the_fc_mode(node: LoraNode, radio: FakeRadio, fc: FakeFc, cmd: Cmd, mode: FcMode) -> None:
    radio.push(Command(5, 11, cmd, 42))

    node.tick(0.0, ip_ok=False)

    assert fc.calls == [("mode", mode)]


def test_command_is_acked_in_the_next_slot_with_the_new_mode(node: LoraNode, radio: FakeRadio) -> None:
    radio.push(Command(5, 11, Cmd.RTL, 42))
    node.tick(0.0, ip_ok=False)
    beacon_then(node, radio, 0.5, seq=6)

    node.tick(1.5, ip_ok=False)

    ack = radio.frames()[0]
    assert isinstance(ack, Ack)
    assert (ack.cmd, ack.result, ack.cmd_id, ack.state.mode) == (Cmd.RTL, CmdResult.OK, 42, 6)


def test_command_for_every_drone_is_executed(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 0, Cmd.LAND, 1))

    node.tick(0.0, ip_ok=False)

    assert fc.calls == [("mode", FcMode.LAND)]


def test_command_for_another_drone_is_ignored(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 12, Cmd.LAND, 1))

    node.tick(0.0, ip_ok=False)

    assert fc.calls == []


def test_command_with_bad_mac_is_ignored(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 11, Cmd.LAND, 1), key=b"\xee" * 16)

    node.tick(0.0, ip_ok=False)

    assert (fc.calls, node.rx_rejected) == ([], 1)


def test_replayed_command_is_ignored(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 11, Cmd.LAND, 1))
    node.tick(0.0, ip_ok=False)
    radio.push(Command(5, 11, Cmd.LAND, 1))

    node.tick(1.0, ip_ok=False)

    assert (len(fc.calls), node.rx_rejected) == (1, 1)


def test_command_without_fc_link_is_answered_no_fc(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    fc.set(connected=False)
    radio.push(Command(5, 11, Cmd.RTL, 9))
    node.tick(0.0, ip_ok=False)
    beacon_then(node, radio, 0.1, seq=6)

    node.tick(1.1, ip_ok=False)

    ack = radio.frames()[0]
    assert isinstance(ack, Ack)
    assert (ack.result, fc.calls) == (CmdResult.NO_FC, [])


def test_resume_restores_the_mode_before_a_lora_hold(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 11, Cmd.HOLD, 1))
    node.tick(0.0, ip_ok=False)
    radio.push(Command(6, 11, Cmd.RESUME, 2))

    node.tick(1.0, ip_ok=False)

    assert fc.calls == [("mode", FcMode.BRAKE), ("mode", FcMode.GUIDED)]


def test_resume_without_a_hold_fails(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    radio.push(Command(5, 11, Cmd.RESUME, 2))
    node.tick(0.0, ip_ok=False)
    beacon_then(node, radio, 0.1, seq=6)

    node.tick(1.1, ip_ok=False)

    ack = radio.frames()[0]
    assert isinstance(ack, Ack)
    assert (ack.result, fc.calls) == (CmdResult.FAILED, [])


def test_fc_failsafe_raises_one_alert(node: LoraNode, radio: FakeRadio, fc: FakeFc) -> None:
    fc.set(failsafe="Battery failsafe", mode=FcMode.RTL)
    node.tick(0.0, ip_ok=False)
    beacon_then(node, radio, 0.1, seq=1)
    node.tick(1.1, ip_ok=False)
    beacon_then(node, radio, 2.0, seq=2)

    node.tick(3.0, ip_ok=False)

    kinds = [type(f) for f in radio.frames()]
    alert = radio.frames()[0]
    assert kinds == [Alert, StatusPos]
    assert isinstance(alert, Alert)
    assert (alert.code, alert.arg) == (AlertCode.FC_FAILSAFE, 6)
    assert DroneFlags.FAILSAFE in alert.state.flags


def test_link_counts_as_fresh_until_the_beacon_timeout(node: LoraNode, radio: FakeRadio) -> None:
    beacon_then(node, radio, 0.0)

    assert (node.fresh(7.9), node.fresh(8.0)) == (True, False)


def test_slot_outside_the_cycle_never_transmits(fc: FakeFc, radio: FakeRadio) -> None:
    n = LoraNode(sysid=11, slot=4, key=KEY, radio=radio, fc=fc)
    beacon_then(n, radio, 0.0)

    n.tick(5.0, ip_ok=False)

    assert radio.sent == []


def test_failed_radio_send_is_not_counted(node: LoraNode, radio: FakeRadio) -> None:
    radio.send_ok = False
    beacon_then(node, radio, 0.0)

    node.tick(1.0, ip_ok=False)

    assert (len(radio.sent), node.tx_frames) == (1, 0)
