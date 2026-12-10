"""Delivery task state machine (one task at a time, GUIDED mode).

    IDLE -> ACCEPTED -> TAKEOFF (if on the ground) -> TRANSIT (cruise band) -> DESCEND (drop altitude)
         -> settle -> RELEASING -> RELEASED / CONFIRMED -> CLIMBING -> RETURNING (RTL) -> DONE -> IDLE

Before the release, the drop-zone check (:mod:`.drop_zone`) must say "clear"; until it does the drone holds over
the drop point, and the DESCEND step timeout aborts the task if it never clears.

Abort (operator, expiry, step timeout, FC failsafe) before the release closes the task as ABORTED and
hands the drone to RTL. Once the servo has been commanded the task always ends RELEASED, CONFIRMED or
ABORTED(RELEASE_FAILED); it is never released twice (see :mod:`.payload`).

The behaviour never fights the flight controller: if the FC switches to RTL or LAND on its own (battery,
fence, GCS-loss failsafe) the task is aborted and the FC keeps control. Any other non-GUIDED mode (the
operator sent HOLD/LOITER from the GCS) pauses the task without aborting it.

Simplified from rescueswarm v1 ``air/delivery.py``: no leases, queues, peer yielding or fence-aware paths
yet; those come back as improvements once the pipeline runs end to end.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import dataclass

from rs_common.config import DeliveryConfig
from rs_common.geo import EN
from rs_common.protocol import DeliveryPhase, DeliveryReason

from ..fc.base import FAILSAFE_MODES, FcMode, FcState, FlightController
from .drop_zone import DropZoneCheck, NoDropZoneCheck
from .payload import PayloadController, ReleaseOutcome

logger = logging.getLogger(__name__)

StatusSink = Callable[[int, DeliveryPhase, DeliveryReason], None]

ACTIVE = (DeliveryPhase.ACCEPTED, DeliveryPhase.TAKEOFF, DeliveryPhase.TRANSIT, DeliveryPhase.DESCEND,
          DeliveryPhase.RELEASING, DeliveryPhase.RELEASED, DeliveryPhase.CONFIRMED, DeliveryPhase.CLIMBING,
          DeliveryPhase.RETURNING)
PRE_RELEASE = (DeliveryPhase.ACCEPTED, DeliveryPhase.TAKEOFF, DeliveryPhase.TRANSIT, DeliveryPhase.DESCEND)


@dataclass(frozen=True, slots=True)
class DeliveryTask:
    task_id: int
    target_id: int
    drop: EN
    drop_alt_m: float
    cruise_alt_m: float
    expiry_s: float          # 0 = none
    slot: int | None         # None = payload controller chooses


class DeliveryBehaviour:
    def __init__(self, fc: FlightController, payload: PayloadController, cfg: DeliveryConfig,
                 emit: StatusSink, drop_zone: DropZoneCheck | None = None) -> None:
        self.fc = fc
        self.payload = payload
        self.drop_zone: DropZoneCheck = drop_zone if drop_zone is not None else NoDropZoneCheck()
        self._zone_held = False
        self.cfg = cfg
        self._emit = emit
        self.task: DeliveryTask | None = None
        self.phase = DeliveryPhase.IDLE
        self.reason = DeliveryReason.NONE
        self._accepted_at = 0.0
        self._phase_at = 0.0
        self._settled_since: float | None = None
        self._released_at: float | None = None
        self._released = False
        self._finished: dict[int, tuple[DeliveryPhase, DeliveryReason]] = {}

    @property
    def ready(self) -> bool:
        """Able to take a task: a usable kit and a working drop-zone check (the PAYLOAD health bit)."""
        return self.payload.kits > 0 and self.drop_zone.ok

    # ------------------------------------------------------------ commands
    def start(self, task: DeliveryTask, fcs: FcState, now: float) -> None:
        """Handle RS_DELIVERY_TASK(action=START). Idempotent on ``task_id``."""
        if self.task is not None and self.task.task_id == task.task_id:
            self._emit(task.task_id, self.phase, self.reason)  # re-sent: repeat where we are
            return
        if task.task_id in self._finished:
            phase, reason = self._finished[task.task_id]
            self._emit(task.task_id, phase, reason)
            return
        reject = self._reject_reason(fcs)
        if reject is not DeliveryReason.NONE:
            logger.warning("task rejected", extra={"task_id": task.task_id, "reason": reject.name})
            self._finished[task.task_id] = (DeliveryPhase.REJECTED, reject)
            self._emit(task.task_id, DeliveryPhase.REJECTED, reject)
            return
        self.task = task
        self._released = False
        self._released_at = None
        self._settled_since = None
        self._zone_held = False
        self._accepted_at = now
        self._set(DeliveryPhase.ACCEPTED, now)
        if fcs.armed and not fcs.landed and fcs.alt_m > 1.0:
            self._goto_transit(now)
        else:
            self._takeoff(now)

    def abort(self, task_id: int, now: float, reason: DeliveryReason = DeliveryReason.OPERATOR_ABORT) -> None:
        """Handle RS_DELIVERY_TASK(action=ABORT) or an internal abort."""
        if self.task is None or self.task.task_id != task_id:
            return
        if self.phase not in PRE_RELEASE:
            return  # released or already on the way home: nothing left to abort
        self._abort(reason, now)

    def _reject_reason(self, fcs: FcState) -> DeliveryReason:
        if self.task is not None:
            return DeliveryReason.BUSY
        if self.payload.kits == 0:
            return DeliveryReason.NO_KITS
        if not self.drop_zone.ok:
            return DeliveryReason.NOT_READY
        if not fcs.connected or not fcs.ekf_ok or int(fcs.gps_fix) < self.cfg.min_gps_fix:
            return DeliveryReason.NOT_READY
        return DeliveryReason.NONE

    # ------------------------------------------------------------ step
    def step(self, fcs: FcState, now: float) -> None:
        t = self.task
        if t is None:
            return
        if self.phase is DeliveryPhase.RELEASING:
            self._poll_release(now)
            return
        if self.phase in PRE_RELEASE:
            if fcs.mode in FAILSAFE_MODES:
                self._abort(DeliveryReason.FC_FAILSAFE, now, take_control=False)
                return
            if t.expiry_s > 0 and now - self._accepted_at > t.expiry_s:
                self._abort(DeliveryReason.EXPIRED, now)
                return
            if now - self._phase_at > self.cfg.step_timeout_s and fcs.mode is FcMode.GUIDED:
                self._abort(DeliveryReason.TIMEOUT, now)
                return
        if self.phase is DeliveryPhase.RETURNING:
            if fcs.landed and not fcs.armed:
                self._finish(now)
            return
        if fcs.mode is not FcMode.GUIDED:
            self._settled_since = None
            return  # paused by the operator (HOLD/LOITER) or in a mode we do not own
        if self.phase is DeliveryPhase.TAKEOFF:
            if fcs.alt_m >= t.cruise_alt_m - 1.0:
                self._goto_transit(now)
        elif self.phase is DeliveryPhase.TRANSIT:
            if fcs.pos.dist(t.drop) < self.cfg.arrive_tol_m and fcs.gs_mps < 1.0:
                self.fc.goto(t.drop, t.drop_alt_m)
                self._set(DeliveryPhase.DESCEND, now)
        elif self.phase is DeliveryPhase.DESCEND:
            self._descend_step(t, fcs, now)
        elif self.phase in (DeliveryPhase.RELEASED, DeliveryPhase.CONFIRMED):
            if now - (self._released_at or now) >= self.cfg.post_release_s:
                self.fc.goto(t.drop, t.cruise_alt_m)
                self._set(DeliveryPhase.CLIMBING, now)
        elif self.phase is DeliveryPhase.CLIMBING and fcs.alt_m >= t.cruise_alt_m - 1.0:
            self._return_home(now)

    def _descend_step(self, t: DeliveryTask, fcs: FcState, now: float) -> None:
        c = self.cfg
        steady = (fcs.pos.dist(t.drop) <= c.arrive_tol_m and abs(fcs.alt_m - t.drop_alt_m) <= c.alt_tol_m
                  and fcs.gs_mps <= c.max_speed_mps and abs(fcs.vz_mps) <= 0.3 and not fcs.failsafe)
        if not steady:
            self._settled_since = None
            return
        if self._settled_since is None:
            self._settled_since = now
        if now - self._settled_since < c.settle_s:
            return
        if self.drop_zone.clear(fcs, t.drop) is not True:
            if not self._zone_held:
                logger.warning("drop zone not clear; holding", extra={"task_id": t.task_id})
                self._zone_held = True
            return
        slot = self.payload.begin_release(t.task_id, now, t.slot)
        if slot is None:
            self._abort(DeliveryReason.NO_KITS, now)
            return
        logger.info("release commanded", extra={"task_id": t.task_id, "slot": slot})
        self._released = True
        self._set(DeliveryPhase.RELEASING, now)

    def _poll_release(self, now: float) -> None:
        assert self.task is not None  # only called while a task is active
        out = self.payload.poll_release(now)
        if out is ReleaseOutcome.PENDING:
            return
        self._released_at = now
        if out is ReleaseOutcome.FAILED:
            self.reason = DeliveryReason.RELEASE_FAILED
            self._set(DeliveryPhase.ABORTED, now)
            self.fc.goto(self.task.drop, self.task.cruise_alt_m)
            self._set(DeliveryPhase.CLIMBING, now)
            return
        self._set(DeliveryPhase.RELEASED, now)
        if out is ReleaseOutcome.RELEASED:
            self._set(DeliveryPhase.CONFIRMED, now)

    # ------------------------------------------------------------ transitions
    def _takeoff(self, now: float) -> None:
        assert self.task is not None
        r = self.fc.arm_and_takeoff(self.task.cruise_alt_m)
        if not r.ok:
            logger.warning("takeoff failed", extra={"task_id": self.task.task_id, "why": r.reason})
            self.reason = DeliveryReason.ARM_FAILED
            self._set(DeliveryPhase.ABORTED, now)
            self._finish(now)
            return
        self._set(DeliveryPhase.TAKEOFF, now)

    def _goto_transit(self, now: float) -> None:
        assert self.task is not None
        self.fc.goto(self.task.drop, self.task.cruise_alt_m)
        self._set(DeliveryPhase.TRANSIT, now)

    def _abort(self, reason: DeliveryReason, now: float, take_control: bool = True) -> None:
        self.reason = reason
        self._set(DeliveryPhase.ABORTED, now)
        if take_control:
            self.fc.set_mode(FcMode.RTL)
        self._set(DeliveryPhase.RETURNING, now)

    def _return_home(self, now: float) -> None:
        self.fc.set_mode(FcMode.RTL)
        self._set(DeliveryPhase.RETURNING, now)

    def _finish(self, now: float) -> None:
        assert self.task is not None
        final = DeliveryPhase.DONE if self._released and self.reason is DeliveryReason.NONE else DeliveryPhase.ABORTED
        self._set(DeliveryPhase.DONE, now)  # always: tells the GCS the drone is free again (reason says how it ended)
        self._finished[self.task.task_id] = (final, self.reason)
        self.task = None
        self.phase = DeliveryPhase.IDLE
        self.reason = DeliveryReason.NONE

    def _set(self, phase: DeliveryPhase, now: float) -> None:
        self.phase = phase
        self._phase_at = now
        tid = self.task.task_id if self.task is not None else 0
        logger.info("delivery phase", extra={"task_id": tid, "phase": phase.name, "reason": self.reason.name})
        self._emit(tid, phase, self.reason)
