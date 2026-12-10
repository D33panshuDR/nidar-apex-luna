"""MissionPlanner: the pure decision core of rs_mission (no I/O, no clock).

Each tick it receives what the core knows (scout reports, delivery tasks, delivery drones, the auto-dispatch
switch) and returns the deliveries to dispatch (automatic mode only). After the runner has executed them and
reported back with ``dispatch_result``, ``publish`` returns the targets whose state changed.
Task state is read back from the core every tick, so a manual dispatch from the UI is handled the same way
as an automatic one, and a restarted rs_mission picks up where the core is.
"""

from __future__ import annotations

import dataclasses
import logging
from collections.abc import Sequence
from dataclasses import dataclass

from rs_common.config import MissionConfig
from rs_common.geo import EN, LatLon, LocalFrame
from shapely.geometry import Polygon

from .dispatch import DroneState, choose_drop_point, drop_offset, pick_drone
from .fusion import CandidateManager, Target, TargetStatus, TrackReport, authorize

logger = logging.getLogger(__name__)

RELEASED_PHASES = frozenset({"RELEASED", "CONFIRMED"})
MAX_ATTEMPTS = 3


@dataclass(frozen=True, slots=True)
class ReportView:
    """A raw scout report as the core stores it."""

    sysid: int
    report_seq: int
    track_id: int
    lat: float
    lon: float
    sigma_m: float
    confidence: float
    n_obs: int
    multiplicity: int
    observed_unix_ms: int


@dataclass(frozen=True, slots=True)
class TaskView:
    """A delivery task as the core stores it."""

    task_id: int
    target_id: int
    vehicle: str
    phase: str
    reason: str
    is_final: bool
    kits_mask: int
    phases_seen: frozenset[str]

    @property
    def released(self) -> bool:
        return self.phase in RELEASED_PHASES or bool(self.phases_seen & RELEASED_PHASES)


@dataclass(frozen=True, slots=True)
class PublishTarget:
    target_id: int
    lat: float
    lon: float
    sigma_m: float
    status: str
    n_obs: int
    confidence: float
    note: str
    task_id: int


@dataclass(frozen=True, slots=True)
class Dispatch:
    vehicle: str
    target_id: int
    lat: float
    lon: float
    drop_alt_m: float
    expiry_s: int


class MissionPlanner:
    def __init__(self, cfg: MissionConfig, frame: LocalFrame, boundary_en: Polygon) -> None:
        self.cfg = cfg
        self.frame = frame
        self.boundary = boundary_en
        self.safe = boundary_en.buffer(-cfg.fusion.drop_margin_m)
        self.cands = CandidateManager(cfg.fusion, boundary_en)
        self._seen: set[tuple[int, int]] = set()
        self._published: dict[int, PublishTarget] = {}
        self._dispatching: dict[int, str] = {}  # target id -> vehicle, until the task shows on the board

    @property
    def targets(self) -> dict[int, Target]:
        return self.cands.targets

    def adopt(self, published: Sequence[PublishTarget]) -> None:
        """Seed from the targets already in the core, so a restart does not duplicate them."""
        for p in published:
            t = Target(tid=p.target_id, pos=self.frame.to_en(LatLon(p.lat, p.lon)), sigma_m=p.sigma_m,
                       status=TargetStatus(p.status), note=p.note, task_id=p.task_id)
            self.cands.adopt(t)
            self._published[t.tid] = p

    def tick(self, reports: Sequence[ReportView], tasks: Sequence[TaskView], drones: Sequence[DroneState],
             auto: bool) -> list[Dispatch]:
        """One decision step. ``drones``: delivery drones only (busy/kits are recomputed from tasks)."""
        self._ingest(reports)
        drones = self._with_task_state(drones, tasks)
        self._reconcile(tasks)
        self._confirm(sum(d.kits for d in drones))
        return self._auto_dispatch(drones, tasks) if auto else []

    def dispatch_result(self, target_id: int, vehicle: str, task_id: int | None, error: str = "") -> None:
        """Called by the runner after it executed a Dispatch action."""
        t = self.targets.get(target_id)
        if t is None:
            return
        if task_id is None:
            self._dispatching.pop(target_id, None)
            t.note = f"dispatch to {vehicle} refused: {error}"
            logger.warning("dispatch refused", extra={"target_id": target_id, "vehicle": vehicle, "error": error})
            return
        t.status, t.task_id, t.note = TargetStatus.TASKED, task_id, f"task {task_id} on {vehicle}"

    # ------------------------------------------------------------------ steps
    def _ingest(self, reports: Sequence[ReportView]) -> None:
        keys = set()
        for r in reports:
            key = (r.sysid, r.report_seq)
            keys.add(key)
            if key in self._seen:
                continue
            self._seen.add(key)
            try:
                pos = self.frame.to_en(LatLon(r.lat, r.lon))
            except ValueError:
                logger.warning("report with invalid coordinates ignored", extra={"sysid": r.sysid, "seq": r.report_seq})
                continue
            tr = TrackReport(src=r.sysid, track_id=r.track_id, pos=pos, sigma_m=max(r.sigma_m, 0.05),
                             conf=r.confidence, n_obs=r.n_obs, multiplicity=max(1, r.multiplicity),
                             t_last=r.observed_unix_ms / 1000.0)
            t = self.cands.on_report(tr)
            if t is None:
                logger.info("report outside boundary ignored", extra={"sysid": r.sysid, "track_id": r.track_id})
        self._seen &= keys  # the core keeps the last 200 reports; anything older will not come back

    @staticmethod
    def _with_task_state(drones: Sequence[DroneState], tasks: Sequence[TaskView]) -> list[DroneState]:
        out = []
        for d in drones:
            mine = sorted((t for t in tasks if t.vehicle == d.callsign), key=lambda t: t.task_id)
            busy = any(not t.is_final for t in mine)
            answered = [t for t in mine if t.phase not in ("PENDING", "UNANSWERED")]
            kits = answered[-1].kits_mask.bit_count() if answered else d.kits
            out.append(dataclasses.replace(d, busy=busy or d.busy, kits=kits))
        return out

    def _reconcile(self, tasks: Sequence[TaskView]) -> None:
        by_target: dict[int, list[TaskView]] = {}
        for k in tasks:
            if k.target_id:
                by_target.setdefault(k.target_id, []).append(k)
        for tid, ks in by_target.items():
            t = self.targets.get(tid)
            if t is None or t.status in (TargetStatus.REJECTED,):
                continue
            ks.sort(key=lambda k: k.task_id)
            self._dispatching.pop(tid, None)
            latest = ks[-1]
            if any(k.released for k in ks):
                t.status, t.task_id = TargetStatus.DELIVERED, next(k.task_id for k in ks if k.released)
                t.note = f"kit released by {next(k.vehicle for k in ks if k.released)}"
            elif not latest.is_final:
                t.status, t.task_id, t.note = TargetStatus.TASKED, latest.task_id, f"task {latest.task_id} {latest.phase}"
            elif len(ks) >= MAX_ATTEMPTS:
                t.status, t.note = TargetStatus.FAILED, f"{len(ks)} attempts failed (last {latest.phase} {latest.reason})"
            else:
                t.status = TargetStatus.CONFIRMED
                t.note = f"task {latest.task_id} {latest.phase} {latest.reason}: will retry".replace("  ", " ")

    def _confirm(self, kits_available: int) -> None:
        for t in self.targets.values():
            if t.status is not TargetStatus.CANDIDATE:
                continue
            d = authorize(t, self.cfg.fusion, self.boundary, kits_available)
            if d.confirm:
                t.status, t.note = TargetStatus.CONFIRMED, "confirmed"
                logger.info("target confirmed", extra={"target_id": t.tid, "n_obs": t.n_obs, "sigma_m": t.sigma_m})
            else:
                t.note = "; ".join(d.reasons)

    def _auto_dispatch(self, drones: list[DroneState], tasks: Sequence[TaskView]) -> list[Dispatch]:
        out: list[Dispatch] = []
        taken = set(self._dispatching.values())
        for t in sorted(self.targets.values(), key=lambda t: t.first_seen):
            if t.status is not TargetStatus.CONFIRMED or t.tid in self._dispatching:
                continue
            failed_on = frozenset(k.vehicle for k in tasks if k.target_id == t.tid and k.is_final)
            free = [d for d in drones if d.callsign not in taken]
            d = pick_drone(free, t.pos, self.cfg.dispatch.min_battery_pct, failed_on)
            if d is None:
                t.note = "waiting for a free delivery drone"
                continue
            others = [o.pos for o in self.targets.values() if o.tid != t.tid and o.open]
            drop = choose_drop_point(t.pos, others, self.safe, drop_offset(self.cfg.dispatch.offset_m, t.sigma_m), d.pos)
            if drop is None:
                t.note = "no safe drop point near the target"
                continue
            ll = self.frame.to_latlon(drop)
            self._dispatching[t.tid] = d.callsign
            taken.add(d.callsign)
            out.append(Dispatch(vehicle=d.callsign, target_id=t.tid, lat=ll.lat, lon=ll.lon,
                                drop_alt_m=self.cfg.dispatch.drop_alt_m, expiry_s=self.cfg.dispatch.expiry_s))
        return out

    def drop_point_for(self, target_id: int, approach_from: EN | None = None) -> LatLon | None:
        """The drop point the planner would use (for an operator's manual dispatch)."""
        t = self.targets.get(target_id)
        if t is None:
            return None
        others = [o.pos for o in self.targets.values() if o.tid != t.tid and o.open]
        drop = choose_drop_point(t.pos, others, self.safe, drop_offset(self.cfg.dispatch.offset_m, t.sigma_m),
                                 approach_from)
        return None if drop is None else self.frame.to_latlon(drop)

    def publish(self) -> list[PublishTarget]:
        """Targets that changed since the last call (call after applying dispatch results)."""
        out: list[PublishTarget] = []
        for t in self.targets.values():
            ll = self.frame.to_latlon(t.pos)
            p = PublishTarget(target_id=t.tid, lat=ll.lat, lon=ll.lon, sigma_m=round(t.sigma_m, 3),
                              status=t.status.value, n_obs=t.n_obs, confidence=round(t.conf_max, 3), note=t.note,
                              task_id=t.task_id)
            if self._published.get(t.tid) != p:
                self._published[t.tid] = p
                out.append(p)
        return out
