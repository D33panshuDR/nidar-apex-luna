"""LoRa backup-link frames: the fixed message set of ADR 0004 and ADR 0006 (docs/reference/protocol.md section 3).

Every frame is at most 16 bytes, followed by a 4-byte MAC. Layout (big-endian):

    byte 0   type (high nibble) | flags (low nibble)
    byte 1   sysid: the sender for drone frames; the target for GCS frames (0 = every drone)
    byte 2   seq: the sender's 8-bit frame counter (replay window)
    byte 3   mode (ArduCopter custom_mode) in every drone frame
    byte 3.. type-specific in GCS frames

Positions in the mission frames (GOTO, TASK, REPORT) are 16-bit signed decimetres east and north of the
mission origin (+-3276.7 m); the older status frame keeps its 12-bit, 2 m grid.

The C++ twin is ``gcs/core/libs/lora/src/frames.cpp``. Both are checked against
``protocol/lora/vectors.json``: change the three together.
"""

from __future__ import annotations

import hashlib
import hmac
from dataclasses import dataclass
from enum import IntEnum, IntFlag

MAC_LEN = 4
MAX_FRAME = 16
MAC_LABEL = b"RSL1"  # domain separation: these MACs are never valid for anything else
POS_UNIT_M = 2.0
POS_UNKNOWN = -2048  # 12-bit east/north value meaning "no position"
POS_LIMIT = 2047
ALT_UNIT_M = 0.5
UNKNOWN_U8 = 0xFF
DM_LIMIT_M = 3276.7  # +-range of a 16-bit decimetre position


class FrameType(IntEnum):
    STATUS_POS = 0x1   # drone -> GCS
    STATUS_AUX = 0x2   # drone -> GCS
    ACK = 0x3          # drone -> GCS
    ALERT = 0x4        # drone -> GCS
    TASK_STATUS = 0x5  # drone -> GCS: delivery task phase
    REPORT = 0x6       # drone -> GCS: geotagged target report
    BEACON = 0x8       # GCS -> every drone
    CMD = 0x9          # GCS -> one drone or every drone
    GOTO = 0xA         # GCS -> one drone: fly to a point (GUIDED, armed)
    TASK = 0xB         # GCS -> one delivery drone: start or abort a delivery
    TARGET_ACK = 0xC   # GCS -> one scout: target report received


class DroneFlags(IntFlag):
    ARMED = 1 << 0
    IP_OK = 1 << 1      # the drone hears the GCS over Wi-Fi
    FC_OK = 1 << 2      # rs_air hears the flight controller
    FAILSAFE = 1 << 3   # the flight controller reported a failsafe


class Cmd(IntEnum):
    RTL = 1
    HOLD = 2    # ArduCopter BRAKE
    LAND = 3
    RESUME = 4  # back to the mode the drone had before the last LoRa HOLD
    GOTO = 5    # only in ACK frames: the answer to a GOTO frame


class CmdResult(IntEnum):
    OK = 0
    FAILED = 1        # the flight controller refused or did not answer
    UNSUPPORTED = 2
    NO_FC = 3


class AlertCode(IntEnum):
    FC_FAILSAFE = 1   # arg: ArduCopter mode the FC switched to
    BATTERY_LOW = 2   # arg: battery %
    FC_LOST = 3


class LoraError(Exception):
    """Base of every LoRa link error."""


class FrameError(LoraError):
    """Bytes that are not a valid frame (wrong length, unknown type, bad MAC)."""


class LoraKeyError(LoraError):
    """The shared link key is missing or malformed."""


@dataclass(frozen=True, slots=True)
class DroneState:
    """Fields every drone frame carries, so each one refreshes mode and armed state at the GCS."""

    sysid: int
    seq: int
    flags: DroneFlags
    mode: int  # ArduCopter custom_mode


@dataclass(frozen=True, slots=True)
class StatusPos:
    state: DroneState
    battery_pct: int | None
    east_m: float | None   # None = no position
    north_m: float | None


@dataclass(frozen=True, slots=True)
class StatusAux:
    state: DroneState
    battery_pct: int | None
    alt_m: float | None
    gps_fix: int
    hdop: float | None
    phase: int   # delivery phase (protocol.DeliveryPhase), 0 for scouts
    kits: int    # loaded kit slots 0-3 as a bitmask


@dataclass(frozen=True, slots=True)
class Ack:
    state: DroneState
    cmd: Cmd
    result: CmdResult
    cmd_id: int


@dataclass(frozen=True, slots=True)
class Alert:
    state: DroneState
    code: int
    arg: int


@dataclass(frozen=True, slots=True)
class Beacon:
    seq: int
    app_ok: bool
    slot_ms: int
    window_ms: int
    n_slots: int


@dataclass(frozen=True, slots=True)
class Command:
    seq: int
    target: int  # 0 = every drone
    cmd: Cmd
    cmd_id: int


@dataclass(frozen=True, slots=True)
class TaskStatus:
    state: DroneState
    task_id: int   # 0..65535
    phase: int     # protocol.DeliveryPhase
    reason: int    # protocol.DeliveryReason
    kits: int      # loaded kit slots bitmask


@dataclass(frozen=True, slots=True)
class Report:
    state: DroneState
    report_seq: int    # 0..65535
    track_id: int      # 0..65535
    east_m: float
    north_m: float
    sigma_m: float     # sent in 0.1 m, at most 25.5 m
    confidence: int    # 0..100 %
    n_obs: int         # sent saturated at 255
    multiplicity: int  # sent saturated at 15
    age_s: int         # seconds since the observation, sent saturated at 15


@dataclass(frozen=True, slots=True)
class Goto:
    seq: int
    target: int
    cmd_id: int
    east_m: float
    north_m: float
    alt_m: float       # above home


@dataclass(frozen=True, slots=True)
class Task:
    seq: int
    target: int
    abort: bool
    task_id: int       # 0..65535
    target_id: int     # 0..65535
    east_m: float
    north_m: float
    drop_alt_m: float
    expiry_s: int      # 0 = none


@dataclass(frozen=True, slots=True)
class TargetAck:
    seq: int
    target: int
    report_seq: int    # 0..65535
    target_id: int
    ack_state: int     # RS_TARGET_ACK.state
    reason: int


Frame = StatusPos | StatusAux | Ack | Alert | TaskStatus | Report | Beacon | Command | Goto | Task | TargetAck
DRONE_FRAMES = (StatusPos, StatusAux, Ack, Alert, TaskStatus, Report)
GCS_FRAMES = (Beacon, Command, Goto, Task, TargetAck)


def _u8(v: int, what: str) -> int:
    if not 0 <= v <= 255:
        raise FrameError(f"{what} {v} is not 0..255")
    return v


def _batt(v: int | None) -> int:
    return UNKNOWN_U8 if v is None else max(0, min(100, v))


def _pos12(metres: float) -> int:
    return max(-POS_LIMIT, min(POS_LIMIT, round(metres / POS_UNIT_M)))


def _signed12(v: int) -> int:
    return v - 0x1000 if v & 0x800 else v


def _u16(v: int, what: str) -> bytes:
    if not 0 <= v <= 0xFFFF:
        raise FrameError(f"{what} {v} is not 0..65535")
    return v.to_bytes(2, "big")


def _dm16(metres: float, what: str) -> bytes:
    if not abs(metres) <= DM_LIMIT_M:
        raise FrameError(f"{what} {metres:.1f} m is beyond +-{DM_LIMIT_M} m of the mission origin")
    return round(metres * 10).to_bytes(2, "big", signed=True)


def _udm16(metres: float, what: str) -> bytes:
    if not 0 <= metres <= 6553.5:
        raise FrameError(f"{what} {metres:.1f} m is not 0..6553.5")
    return round(metres * 10).to_bytes(2, "big")


def _i16(b: bytes) -> float:
    return int.from_bytes(b, "big", signed=True) / 10.0


def _header(ftype: FrameType, flags: int, sysid: int, seq: int) -> bytearray:
    return bytearray([(ftype << 4) | (flags & 0x0F), _u8(sysid, "sysid"), _u8(seq, "seq")])


def encode(f: Frame) -> bytes:
    """Frame body without the MAC."""
    if isinstance(f, DRONE_FRAMES):
        s = f.state
        ftype = {StatusPos: FrameType.STATUS_POS, StatusAux: FrameType.STATUS_AUX, Ack: FrameType.ACK,
                 Alert: FrameType.ALERT, TaskStatus: FrameType.TASK_STATUS, Report: FrameType.REPORT}[type(f)]
        b = _header(ftype, int(s.flags), s.sysid, s.seq)
        b.append(_u8(s.mode, "mode"))
        if isinstance(f, StatusPos):
            b.append(_batt(f.battery_pct))
            if f.east_m is None or f.north_m is None:
                e = n = POS_UNKNOWN
            else:
                e, n = _pos12(f.east_m), _pos12(f.north_m)
            packed = ((e & 0xFFF) << 12) | (n & 0xFFF)
            b += packed.to_bytes(3, "big")
        elif isinstance(f, StatusAux):
            b.append(_batt(f.battery_pct))
            b.append(UNKNOWN_U8 if f.alt_m is None else max(0, min(254, round(f.alt_m / ALT_UNIT_M))))
            hd = 15 if f.hdop is None else max(0, min(14, round(f.hdop * 2)))
            b.append((hd << 4) | (f.gps_fix & 0x0F))
            b.append(((f.kits & 0x0F) << 4) | (f.phase & 0x0F))
        elif isinstance(f, Ack):
            b.append((int(f.cmd) << 4) | (int(f.result) & 0x0F))
            b.append(_u8(f.cmd_id, "cmd_id"))
        elif isinstance(f, TaskStatus):
            b += _u16(f.task_id, "task_id")
            b.append(((f.reason & 0x0F) << 4) | (f.phase & 0x0F))
            b.append(_u8(f.kits, "kits"))
        elif isinstance(f, Report):
            b += _u16(f.report_seq, "report_seq") + _u16(f.track_id, "track_id")
            b += _dm16(f.east_m, "east") + _dm16(f.north_m, "north")
            b.append(max(0, min(255, round(f.sigma_m * 10))))
            b.append(max(0, min(100, f.confidence)))
            b.append(max(0, min(255, f.n_obs)))
            b.append((max(0, min(15, f.multiplicity)) << 4) | max(0, min(15, f.age_s)))
        else:
            b.append(_u8(f.code, "code"))
            b.append(_u8(f.arg, "arg"))
        return bytes(b)
    if isinstance(f, Beacon):
        b = _header(FrameType.BEACON, 1 if f.app_ok else 0, 0, f.seq)
        b += bytes([_u8(f.slot_ms // 10, "slot_ms/10"), _u8(f.window_ms // 10, "window_ms/10"),
                    _u8(f.n_slots, "n_slots")])
        return bytes(b)
    if isinstance(f, Command):
        if f.cmd is Cmd.GOTO:
            raise FrameError("GOTO is its own frame type, not a CMD")
        b = _header(FrameType.CMD, 0, f.target, f.seq)
        b += bytes([int(f.cmd), _u8(f.cmd_id, "cmd_id")])
        return bytes(b)
    if isinstance(f, Goto):
        b = _header(FrameType.GOTO, 0, f.target, f.seq)
        b.append(_u8(f.cmd_id, "cmd_id"))
        b += _dm16(f.east_m, "east") + _dm16(f.north_m, "north") + _udm16(f.alt_m, "alt")
        return bytes(b)
    if isinstance(f, Task):
        b = _header(FrameType.TASK, 1 if f.abort else 0, f.target, f.seq)
        b += _u16(f.task_id, "task_id") + _u16(f.target_id, "target_id")
        b += _dm16(f.east_m, "east") + _dm16(f.north_m, "north")
        b += _udm16(f.drop_alt_m, "drop_alt") + _u16(f.expiry_s, "expiry_s")
        return bytes(b)
    b = _header(FrameType.TARGET_ACK, 0, f.target, f.seq)
    b += _u16(f.report_seq, "report_seq") + _u16(f.target_id, "target_id")
    b += bytes([_u8(f.ack_state, "ack_state"), _u8(f.reason, "reason")])
    return bytes(b)


_LENGTHS = {FrameType.STATUS_POS: 8, FrameType.STATUS_AUX: 8, FrameType.ACK: 6, FrameType.ALERT: 6,
            FrameType.TASK_STATUS: 8, FrameType.REPORT: 16, FrameType.BEACON: 6, FrameType.CMD: 5,
            FrameType.GOTO: 10, FrameType.TASK: 15, FrameType.TARGET_ACK: 9}


def decode(body: bytes) -> Frame:
    """Parse a frame body (MAC already checked and removed).

    Raises:
        FrameError: unknown type, wrong length or an out-of-range field.
    """
    if len(body) < 3:
        raise FrameError(f"frame of {len(body)} bytes is too short")
    try:
        ftype = FrameType(body[0] >> 4)
    except ValueError as err:
        raise FrameError(f"unknown frame type {body[0] >> 4}") from err
    if len(body) != _LENGTHS[ftype]:
        raise FrameError(f"{ftype.name} must be {_LENGTHS[ftype]} bytes, got {len(body)}")
    flags, sysid, seq = body[0] & 0x0F, body[1], body[2]
    if ftype is FrameType.BEACON:
        return Beacon(seq, bool(flags & 1), body[3] * 10, body[4] * 10, body[5])
    if ftype is FrameType.CMD:
        try:
            cmd = Cmd(body[3])
        except ValueError as err:
            raise FrameError(f"unknown command {body[3]}") from err
        if cmd is Cmd.GOTO:
            raise FrameError("GOTO is its own frame type, not a CMD")
        return Command(seq, sysid, cmd, body[4])
    if ftype is FrameType.GOTO:
        return Goto(seq, sysid, body[3], _i16(body[4:6]), _i16(body[6:8]), int.from_bytes(body[8:10], "big") / 10.0)
    if ftype is FrameType.TASK:
        return Task(seq, sysid, bool(flags & 1), int.from_bytes(body[3:5], "big"), int.from_bytes(body[5:7], "big"),
                    _i16(body[7:9]), _i16(body[9:11]), int.from_bytes(body[11:13], "big") / 10.0,
                    int.from_bytes(body[13:15], "big"))
    if ftype is FrameType.TARGET_ACK:
        return TargetAck(seq, sysid, int.from_bytes(body[3:5], "big"), int.from_bytes(body[5:7], "big"), body[7],
                         body[8])
    state = DroneState(sysid, seq, DroneFlags(flags), body[3])
    if ftype is FrameType.STATUS_POS:
        packed = int.from_bytes(body[5:8], "big")
        e, n = _signed12(packed >> 12), _signed12(packed & 0xFFF)
        pos = (None, None) if e == POS_UNKNOWN and n == POS_UNKNOWN else (e * POS_UNIT_M, n * POS_UNIT_M)
        return StatusPos(state, None if body[4] == UNKNOWN_U8 else body[4], pos[0], pos[1])
    if ftype is FrameType.STATUS_AUX:
        hd = body[6] >> 4
        return StatusAux(state, None if body[4] == UNKNOWN_U8 else body[4],
                         None if body[5] == UNKNOWN_U8 else body[5] * ALT_UNIT_M, body[6] & 0x0F,
                         None if hd == 15 else hd / 2, body[7] & 0x0F, body[7] >> 4)
    if ftype is FrameType.ACK:
        try:
            return Ack(state, Cmd(body[4] >> 4), CmdResult(body[4] & 0x0F), body[5])
        except ValueError as err:
            raise FrameError(f"bad ACK byte {body[4]:#04x}") from err
    if ftype is FrameType.TASK_STATUS:
        return TaskStatus(state, int.from_bytes(body[4:6], "big"), body[6] & 0x0F, body[6] >> 4, body[7])
    if ftype is FrameType.REPORT:
        return Report(state, int.from_bytes(body[4:6], "big"), int.from_bytes(body[6:8], "big"), _i16(body[8:10]),
                      _i16(body[10:12]), body[12] / 10.0, body[13], body[14], body[15] >> 4, body[15] & 0x0F)
    return Alert(state, body[4], body[5])


# ---------------------------------------------------------------- MAC
def mac(key: bytes, body: bytes) -> bytes:
    return hmac.new(key, MAC_LABEL + body, hashlib.sha256).digest()[:MAC_LEN]


def seal(key: bytes, body: bytes) -> bytes:
    """Body plus MAC: the bytes that go on the air."""
    if len(body) > MAX_FRAME:
        raise FrameError(f"frame of {len(body)} bytes exceeds {MAX_FRAME}")
    return body + mac(key, body)


def open_sealed(key: bytes, data: bytes) -> bytes:
    """Check the MAC and return the body.

    Raises:
        FrameError: too short, too long, or the MAC does not match.
    """
    if not MAC_LEN + 3 <= len(data) <= MAX_FRAME + MAC_LEN:
        raise FrameError(f"{len(data)} bytes is not a sealed frame")
    body, tag = data[:-MAC_LEN], data[-MAC_LEN:]
    if not hmac.compare_digest(mac(key, body), tag):
        raise FrameError("bad MAC")
    return body


def parse_key(text: str) -> bytes:
    """The shared link key, given as hex (at least 16 bytes).

    Raises:
        LoraKeyError: not hex, or shorter than 16 bytes.
    """
    try:
        key = bytes.fromhex(text.strip())
    except ValueError as err:
        raise LoraKeyError("LoRa key must be hex") from err
    if len(key) < 16:
        raise LoraKeyError(f"LoRa key must be at least 16 bytes, got {len(key)}")
    return key


class SeqWindow:
    """Rejects replayed and duplicate frames from one sender.

    A frame is fresh if its seq is 1..127 ahead of the last accepted one (8-bit wrap). After ``resync_s``
    without a valid frame (sender restarted, long outage) any seq is accepted again: a replay is only
    possible after that much silence on a link that is already broken.
    """

    def __init__(self, resync_s: float = 30.0) -> None:
        self.resync_s = resync_s
        self._last: int | None = None
        self._last_t = float("-inf")
        self.rejected = 0

    def accept(self, seq: int, now: float) -> bool:
        if self._last is None or now - self._last_t > self.resync_s or 1 <= ((seq - self._last) & 0xFF) <= 127:
            self._last, self._last_t = seq, now
            return True
        self.rejected += 1
        return False
