"""The drone's end of the LoRa backup link (ADR 0004, ADR 0005, ADR 0006).

Star topology, GCS-led time slots: the GCS module (ROOT) broadcasts a BEACON at the start of every cycle,
then may send commands in its window; each drone (SLAVE) transmits exactly one frame in its own slot::

    | BEACON + GCS commands (window_ms) | slot 0 | slot 1 | ... | slot n-1 |   then the next BEACON

A drone transmits only while beacons are fresh, so a drone never talks over a GCS that is not there. Its frame
is, in order of priority: a pending ACK, a pending ALERT, else a data frame (TASK_STATUS, then REPORT) and its
status (STATUS_POS and STATUS_AUX in turn) taking turns, so reports never starve the status the GCS lives on.

Commands and GOTO are executed on the FC through the :class:`~rs_air.fc.base.FlightController` and answered
with an ACK in the next slot. TASK and TARGET_ACK frames go to the agent through ``on_task`` and
``on_target_ack``; the agent offers target reports and delivery phases back with :meth:`LoraNode.offer_report`
and :meth:`LoraNode.offer_task_status`. The node holds no I/O of its own: radio, FC and clock are passed in.
"""

from __future__ import annotations

import logging
from collections import OrderedDict, deque
from collections.abc import Callable
from dataclasses import dataclass

from rs_common.geo import EN
from rs_common.protocol import DeliveryPhase

from ..fc.base import COPTER_MODE_NUM, FcMode, FcState, FlightController
from .frames import (
    DM_LIMIT_M,
    Ack,
    Alert,
    AlertCode,
    Beacon,
    Cmd,
    CmdResult,
    Command,
    DroneFlags,
    DroneState,
    Frame,
    FrameError,
    Goto,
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
    seal,
)
from .radio import Radio

logger = logging.getLogger(__name__)

UNKNOWN_MODE = 255
CMD_MODES = {Cmd.RTL: FcMode.RTL, Cmd.LAND: FcMode.LAND, Cmd.HOLD: FcMode.BRAKE}
TASK_STATUS_REPEAT_S = 10.0  # an unchanged delivery phase is re-sent this often, in case one frame was lost
# Phases the GCS must see even when the next one follows within a slot: an answer to the task, the release
# (rs_mission marks the target delivered on it) and the end. Other phases may be skipped for the next one.
MILESTONE_PHASES = frozenset({DeliveryPhase.ACCEPTED, DeliveryPhase.RELEASED, DeliveryPhase.CONFIRMED,
                              DeliveryPhase.DONE, DeliveryPhase.ABORTED, DeliveryPhase.REJECTED})
MAX_QUEUED_REPORTS = 8


@dataclass(frozen=True, slots=True)
class PayloadInfo:
    phase: int = 0  # protocol.DeliveryPhase
    kits: int = 0   # loaded slots bitmask


@dataclass(frozen=True, slots=True)
class ReportOffer:
    """A target report to carry over LoRa (the fields of RS_TARGET_REPORT, position in the mission frame)."""

    report_seq: int
    track_id: int
    pos: EN
    sigma_m: float
    confidence: int     # %
    n_obs: int
    multiplicity: int
    observed_s: float   # same clock as ``tick``'s ``now``


class LoraNode:
    def __init__(self, sysid: int, slot: int, key: bytes, radio: Radio, fc: FlightController,
                 beacon_timeout_s: float = 12.0, resync_s: float = 10.0) -> None:
        """
        Args:
            sysid: this drone's MAVLink sysid (carried in every frame).
            slot: this drone's slot in the GCS cycle (fleet.yaml ``lora_slot``, default its index by sysid).
            key: the shared link key (``RS_LORA_KEY``).
            beacon_timeout_s: the link counts as up while a beacon arrived within this time.
            resync_s: silence after which the GCS frame counter is trusted again (GCS restart).
        """
        self.sysid = sysid
        self.slot = slot
        self.key = key
        self.radio = radio
        self.fc = fc
        self.beacon_timeout_s = beacon_timeout_s
        self._window = SeqWindow(resync_s)
        self._seq = 0
        self._last_beacon = float("-inf")
        self._slot_at: float | None = None
        self._acks: deque[Ack] = deque(maxlen=4)
        self._alerts: deque[Alert] = deque(maxlen=4)
        self._aux_next = False
        self._pre_hold: FcMode | None = None
        self._last_failsafe = ""
        self._fc_was_ok = False
        self.app_ok = False
        self.rx_frames = 0
        self.rx_rejected = 0
        self.tx_frames = 0
        self._warned_slot = False
        self.on_task: Callable[[Task], None] | None = None
        self.on_target_ack: Callable[[TargetAck], None] | None = None
        self._reports: OrderedDict[int, ReportOffer] = OrderedDict()  # by track id, oldest first
        self._task_status: deque[tuple[int, int, int, int]] = deque(maxlen=8)  # unsent (task_id, phase, reason, kits)
        self._task_status_sent: tuple[int, int, int, int] | None = None
        self._task_status_at = float("-inf")
        self._data_turn = True

    # ------------------------------------------------------------ state
    def fresh(self, now: float) -> bool:
        """A GCS beacon was heard within ``beacon_timeout_s``."""
        return now - self._last_beacon < self.beacon_timeout_s

    def _state(self, fcs: FcState, ip_ok: bool) -> DroneState:
        flags = DroneFlags(0)
        if fcs.armed:
            flags |= DroneFlags.ARMED
        if ip_ok:
            flags |= DroneFlags.IP_OK
        if fcs.connected:
            flags |= DroneFlags.FC_OK
        if fcs.failsafe:
            flags |= DroneFlags.FAILSAFE
        self._seq = (self._seq + 1) & 0xFF
        return DroneState(self.sysid, self._seq, flags, COPTER_MODE_NUM.get(fcs.mode, UNKNOWN_MODE))

    # ------------------------------------------------------------ data offered by the agent
    def offer_report(self, r: ReportOffer) -> None:
        """Queue a target report; a newer report of the same track replaces the queued one."""
        if not 0 <= r.report_seq <= 0xFFFF or abs(r.pos.e) > DM_LIMIT_M or abs(r.pos.n) > DM_LIMIT_M:
            logger.warning("target report does not fit a LoRa frame; IP only",
                           extra={"report_seq": r.report_seq, "track_id": r.track_id})
            return
        self._reports.pop(r.track_id & 0xFFFF, None)
        self._reports[r.track_id & 0xFFFF] = r
        while len(self._reports) > MAX_QUEUED_REPORTS:
            self._reports.popitem(last=False)

    def report_acked(self, report_seq: int) -> None:
        """The GCS acknowledged a report (over IP or LoRa): stop sending it."""
        for track, r in list(self._reports.items()):
            if r.report_seq == report_seq:
                del self._reports[track]

    def offer_task_status(self, task_id: int, phase: int, reason: int, kits: int, now: float) -> None:
        """Queue the delivery phase when it changed, or every ``TASK_STATUS_REPEAT_S`` while unchanged.

        Changes go out in order. An unsent phase that is not in ``MILESTONE_PHASES`` is replaced by the next one.
        """
        if not 0 <= task_id <= 0xFFFF:
            return  # a task that came over IP with a larger id: its status stays on IP
        key = (task_id, phase, reason, kits & 0xFF)
        last = self._task_status[-1] if self._task_status else self._task_status_sent
        if key == last and (self._task_status or now - self._task_status_at < TASK_STATUS_REPEAT_S):
            return
        if self._task_status and self._task_status[-1][1] not in MILESTONE_PHASES:
            self._task_status.pop()
        self._task_status.append(key)

    # ------------------------------------------------------------ loop
    def tick(self, now: float, ip_ok: bool, payload: PayloadInfo = PayloadInfo()) -> None:
        """Receive, execute commands, raise alerts, and transmit in this drone's slot."""
        for rx in self.radio.receive():
            self._on_rx(rx.data, now, ip_ok)
        fcs = self.fc.state()
        self._watch_fc(fcs)
        if self._slot_at is not None and now >= self._slot_at:
            self._slot_at = None
            if self.fresh(now):
                self._transmit(self._next_frame(self.fc.state(), ip_ok, payload, now))

    def _on_rx(self, data: bytes, now: float, ip_ok: bool) -> None:
        try:
            frame = decode(open_sealed(self.key, data))
        except FrameError as err:
            self.rx_rejected += 1
            logger.debug("lora frame rejected", extra={"error": str(err), "len": len(data)})
            return
        if not isinstance(frame, (Beacon, Command, Goto, Task, TargetAck)):
            return  # another drone's frame (only a ROOT should hear those)
        if not self._window.accept(frame.seq, now):
            self.rx_rejected += 1
            logger.warning("lora frame replayed or duplicated", extra={"seq": frame.seq})
            return
        self.rx_frames += 1
        if isinstance(frame, Beacon):
            self._on_beacon(frame, now)
        elif frame.target not in (0, self.sysid):
            return
        elif isinstance(frame, Command):
            self._on_command(frame, ip_ok)
        elif isinstance(frame, Goto):
            self._on_goto(frame, ip_ok)
        elif isinstance(frame, Task):
            if self.on_task is not None:
                self.on_task(frame)
        elif self.on_target_ack is not None:
            self.on_target_ack(frame)

    def _on_beacon(self, b: Beacon, now: float) -> None:
        if not self.fresh(now):
            logger.info("lora link up: GCS beacon heard", extra={"slot_ms": b.slot_ms, "n_slots": b.n_slots})
        self._last_beacon = now
        self.app_ok = b.app_ok
        if self.slot >= b.n_slots:
            if not self._warned_slot:
                self._warned_slot = True
                logger.error("lora slot outside the GCS cycle; not transmitting",
                             extra={"slot": self.slot, "n_slots": b.n_slots})
            return
        self._slot_at = now + (b.window_ms + self.slot * b.slot_ms) / 1000.0

    def _on_command(self, c: Command, ip_ok: bool) -> None:
        fcs = self.fc.state()
        result = self._execute(c.cmd, fcs)
        logger.info("lora command", extra={"cmd": c.cmd.name, "cmd_id": c.cmd_id, "result": result.name,
                                           "broadcast": c.target == 0})
        self._acks.append(Ack(self._state(self.fc.state(), ip_ok), c.cmd, result, c.cmd_id))

    def _on_goto(self, g: Goto, ip_ok: bool) -> None:
        fcs = self.fc.state()
        if not fcs.connected:
            result = CmdResult.NO_FC
        elif not fcs.armed or fcs.mode is not FcMode.GUIDED:
            result = CmdResult.FAILED  # the GCS's own rule: goto only steers an armed drone already in GUIDED
        else:
            result = CmdResult.OK if self.fc.goto(EN(g.east_m, g.north_m), g.alt_m).ok else CmdResult.FAILED
        logger.info("lora goto", extra={"cmd_id": g.cmd_id, "east_m": g.east_m, "north_m": g.north_m,
                                        "alt_m": g.alt_m, "result": result.name})
        self._acks.append(Ack(self._state(self.fc.state(), ip_ok), Cmd.GOTO, result, g.cmd_id))

    def _execute(self, cmd: Cmd, fcs: FcState) -> CmdResult:
        if not fcs.connected:
            return CmdResult.NO_FC
        if cmd is Cmd.RESUME:
            if self._pre_hold is None or fcs.mode is not FcMode.BRAKE:
                return CmdResult.FAILED  # nothing to resume: not in a HOLD that came over LoRa
            target = self._pre_hold
        else:
            target = CMD_MODES[cmd]
        if cmd is Cmd.HOLD and fcs.mode is not FcMode.BRAKE:
            self._pre_hold = fcs.mode
        r = self.fc.set_mode(target)
        if r.ok and cmd is not Cmd.HOLD:
            self._pre_hold = None
        return CmdResult.OK if r.ok else CmdResult.FAILED

    def _watch_fc(self, fcs: FcState) -> None:
        if fcs.failsafe and fcs.failsafe != self._last_failsafe:
            self._alerts.append(Alert(DroneState(self.sysid, 0, DroneFlags(0), 0), AlertCode.FC_FAILSAFE,
                                      COPTER_MODE_NUM.get(fcs.mode, UNKNOWN_MODE)))
        self._last_failsafe = fcs.failsafe
        if self._fc_was_ok and not fcs.connected:
            self._alerts.append(Alert(DroneState(self.sysid, 0, DroneFlags(0), 0), AlertCode.FC_LOST, 0))
        self._fc_was_ok = fcs.connected

    def _next_frame(self, fcs: FcState, ip_ok: bool, payload: PayloadInfo, now: float) -> Frame:
        if self._acks:
            return self._acks.popleft()
        st = self._state(fcs, ip_ok)
        if self._alerts:
            a = self._alerts.popleft()
            return Alert(st, a.code, a.arg)  # stamped now: current mode, flags and a fresh seq
        self._data_turn = not self._data_turn
        if self._data_turn:
            if self._task_status:
                self._task_status_sent, self._task_status_at = self._task_status.popleft(), now
                task_id, phase, reason, kits = self._task_status_sent
                return TaskStatus(st, task_id, phase, reason, kits)
            if self._reports:
                _, r = self._reports.popitem(last=False)
                return Report(st, r.report_seq, r.track_id & 0xFFFF, r.pos.e, r.pos.n, r.sigma_m, r.confidence,
                              r.n_obs, r.multiplicity, max(0, min(15, round(now - r.observed_s))))
        batt = fcs.batt_pct if fcs.connected else None
        self._aux_next = not self._aux_next
        if not self._aux_next:
            return StatusAux(st, batt, fcs.alt_m if fcs.connected else None, int(fcs.gps_fix), None,
                             payload.phase, payload.kits)
        if not fcs.connected:
            return StatusPos(st, batt, None, None)
        return StatusPos(st, batt, fcs.pos.e, fcs.pos.n)

    def _transmit(self, frame: Frame) -> None:
        if self.radio.send(seal(self.key, encode(frame))):
            self.tx_frames += 1
