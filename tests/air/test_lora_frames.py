"""LoRa frame codec, MAC and replay window, against the vectors shared with the C++ core."""
import json
from pathlib import Path

import pytest
from hypothesis import given
from hypothesis import strategies as st
from rs_air.lora.frames import (
    Ack,
    Alert,
    Beacon,
    Cmd,
    CmdResult,
    Command,
    DroneFlags,
    DroneState,
    FrameError,
    Goto,
    LoraKeyError,
    Report,
    SeqWindow,
    StatusAux,
    StatusPos,
    TargetAck,
    Task,
    TaskStatus,
    decode,
    encode,
    open_sealed,
    parse_key,
    seal,
)

VECTORS = json.loads((Path(__file__).parents[2] / "protocol" / "lora" / "vectors.json").read_text())
KEY = bytes.fromhex(VECTORS["key"])


def frame_from(v: dict) -> object:
    t = v["type"]
    if t == "BEACON":
        return Beacon(v["seq"], v["app_ok"], v["slot_ms"], v["window_ms"], v["n_slots"])
    if t == "CMD":
        return Command(v["seq"], v["target"], Cmd[v["cmd"]], v["cmd_id"])
    if t == "GOTO":
        return Goto(v["seq"], v["target"], v["cmd_id"], v["east_m"], v["north_m"], v["alt_m"])
    if t == "TASK":
        return Task(v["seq"], v["target"], v["abort"], v["task_id"], v["target_id"], v["east_m"], v["north_m"],
                    v["drop_alt_m"], v["expiry_s"])
    if t == "TARGET_ACK":
        return TargetAck(v["seq"], v["target"], v["report_seq"], v["target_id"], v["ack_state"], v["reason"])
    s = DroneState(v["sysid"], v["seq"], DroneFlags(v["flags"]), v["mode"])
    if t == "STATUS_POS":
        return StatusPos(s, v["battery_pct"], v["east_m"], v["north_m"])
    if t == "STATUS_AUX":
        return StatusAux(s, v["battery_pct"], v["alt_m"], v["gps_fix"], v["hdop"], v["phase"], v["kits"])
    if t == "ACK":
        return Ack(s, Cmd[v["cmd"]], CmdResult[v["result"]], v["cmd_id"])
    if t == "TASK_STATUS":
        return TaskStatus(s, v["task_id"], v["phase"], v["reason"], v["kits"])
    if t == "REPORT":
        return Report(s, v["report_seq"], v["track_id"], v["east_m"], v["north_m"], v["sigma_m"], v["confidence"],
                      v["n_obs"], v["multiplicity"], v["age_s"])
    return Alert(s, v["code"], v["arg"])


@pytest.mark.parametrize("v", VECTORS["frames"], ids=lambda v: v["name"])
def test_vector_encodes_to_the_shared_bytes(v: dict) -> None:
    f = frame_from(v)

    sealed = seal(KEY, encode(f))

    assert sealed.hex() == v["sealed"]


@pytest.mark.parametrize("v", VECTORS["frames"], ids=lambda v: v["name"])
def test_vector_decodes_to_the_shared_fields(v: dict) -> None:
    f = decode(open_sealed(KEY, bytes.fromhex(v["sealed"])))

    assert f == frame_from(v)


@pytest.mark.parametrize("v", VECTORS["invalid"], ids=lambda v: v["name"])
def test_invalid_vector_is_rejected(v: dict) -> None:
    with pytest.raises(FrameError):
        decode(open_sealed(KEY, bytes.fromhex(v["sealed"])))


def test_largest_frame_is_sixteen_bytes_plus_mac() -> None:
    sizes = {len(bytes.fromhex(v["sealed"])) for v in VECTORS["frames"]}

    assert max(sizes) == 20


@pytest.mark.parametrize("frame", [
    Goto(1, 11, 1, 3276.8, 0.0, 10.0),
    Goto(1, 11, 1, 0.0, -3300.0, 10.0),
    Goto(1, 11, 1, 0.0, 0.0, -1.0),
    Task(1, 12, False, 65536, 1, 0.0, 0.0, 8.0, 0),
    Task(1, 12, False, 1, 1, 0.0, 0.0, 8.0, 70000),
    Report(DroneState(1, 1, DroneFlags(0), 4), 1, 1, 5000.0, 0.0, 1.0, 50, 1, 1, 0),
    TargetAck(1, 1, 65536, 1, 1, 0),
    Command(1, 11, Cmd.GOTO, 1),
], ids=["goto_east", "goto_north", "goto_alt", "task_id", "expiry", "report_east", "ack_report_seq", "cmd_goto"])
def test_field_outside_its_wire_range_is_refused(frame: object) -> None:
    with pytest.raises(FrameError):
        encode(frame)  # type: ignore[arg-type]


def test_frame_sealed_with_another_key_is_rejected() -> None:
    sealed = seal(b"\x01" * 16, encode(Command(1, 11, Cmd.RTL, 1)))

    with pytest.raises(FrameError, match="MAC"):
        open_sealed(KEY, sealed)


def test_position_beyond_range_saturates_at_4094_m() -> None:
    f = StatusPos(DroneState(1, 1, DroneFlags(0), 0), 50, 9000.0, -9000.0)

    back = decode(encode(f))

    assert isinstance(back, StatusPos)
    assert (back.east_m, back.north_m) == (4094.0, -4094.0)


def test_negative_altitude_is_sent_as_zero() -> None:
    f = StatusAux(DroneState(1, 1, DroneFlags(0), 0), 50, -3.0, 3, 1.0, 0, 0)

    back = decode(encode(f))

    assert isinstance(back, StatusAux)
    assert back.alt_m == 0.0


def test_sysid_above_255_is_refused() -> None:
    with pytest.raises(FrameError):
        encode(Command(1, 300, Cmd.RTL, 1))


@given(st.binary(max_size=16))
def test_arbitrary_bytes_never_raise_anything_but_frame_error(data: bytes) -> None:
    try:
        decode(data)
    except FrameError:
        pass


@given(st.integers(0, 254), st.integers(0, 255), st.integers(0, 15), st.integers(0, 255),
       st.one_of(st.none(), st.integers(0, 100)),
       st.floats(-4094, 4094, allow_nan=False), st.floats(-4094, 4094, allow_nan=False))
def test_status_pos_round_trips_within_one_metre(sysid: int, seq: int, flags: int, mode: int, batt: int | None,
                                                 e: float, n: float) -> None:
    f = StatusPos(DroneState(sysid, seq, DroneFlags(flags), mode), batt, e, n)

    back = decode(open_sealed(KEY, seal(KEY, encode(f))))

    assert isinstance(back, StatusPos)
    assert back.state == f.state and back.battery_pct == batt
    assert back.east_m is not None and back.north_m is not None
    assert abs(back.east_m - e) <= 1.0 and abs(back.north_m - n) <= 1.0


@pytest.mark.parametrize("text", ["00" * 16, "ab" * 32, " 00112233445566778899aabbccddeeff\n"])
def test_parse_key_accepts_16_or_more_hex_bytes(text: str) -> None:
    assert len(parse_key(text)) >= 16


@pytest.mark.parametrize("text", ["00" * 15, "zz" * 16, ""])
def test_parse_key_refuses_short_or_non_hex(text: str) -> None:
    with pytest.raises(LoraKeyError):
        parse_key(text)


def test_seq_window_accepts_the_first_frame() -> None:
    w = SeqWindow()

    assert w.accept(200, 0.0)


@pytest.mark.parametrize(("seq", "fresh"), [(11, True), (137, True), (138, False), (10, False), (9, False),
                                            (0, False)])
def test_seq_window_accepts_up_to_127_ahead(seq: int, fresh: bool) -> None:
    w = SeqWindow()
    w.accept(10, 0.0)

    assert w.accept(seq, 1.0) is fresh


def test_seq_window_wraps_at_256() -> None:
    w = SeqWindow()
    w.accept(250, 0.0)

    assert w.accept(3, 1.0)


def test_seq_window_resyncs_after_silence() -> None:
    w = SeqWindow(resync_s=10.0)
    w.accept(100, 0.0)

    assert w.accept(5, 10.5)
