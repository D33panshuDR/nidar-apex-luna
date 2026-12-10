"""Glue between the core (gRPC, via rsctl.Gcs) and the pure MissionPlanner."""

from __future__ import annotations

import logging
from typing import Protocol

from rs.v1 import fleet_pb2, targets_pb2
from rs_common.geo import LatLon, LocalFrame

from .dispatch import DroneState
from .planner import Dispatch, MissionPlanner, PublishTarget, ReportView, TaskView

logger = logging.getLogger(__name__)


class CoreApi(Protocol):
    """The parts of rsctl.Gcs the runner uses (a fake in tests)."""

    def board(self) -> targets_pb2.Board: ...
    def vehicles(self) -> list[fleet_pb2.VehicleInfo]: ...
    def telemetry(self) -> dict[str, fleet_pb2.Telemetry]: ...
    def upsert_target(self, t: targets_pb2.Target) -> object: ...
    def dispatch(self, v: str, lat: float, lon: float, target_id: int = 0, drop_alt_m: float = 0,
                 expiry_s: int = 0) -> int: ...


class DispatchRefused(Exception):
    """The core refused a dispatch (raised by CoreApi.dispatch implementations)."""


def reports_of(b: targets_pb2.Board) -> list[ReportView]:
    return [ReportView(sysid=r.sysid, report_seq=r.report_seq, track_id=r.track_id, lat=r.lat_deg, lon=r.lon_deg,
                       sigma_m=r.sigma_m, confidence=r.confidence, n_obs=r.n_obs, multiplicity=r.multiplicity,
                       observed_unix_ms=r.observed_unix_ms) for r in b.reports]


def tasks_of(b: targets_pb2.Board) -> list[TaskView]:
    return [TaskView(task_id=k.task_id, target_id=k.target_id, vehicle=k.vehicle, phase=k.phase, reason=k.reason,
                     is_final=k.is_final, kits_mask=k.kits_mask, phases_seen=frozenset(h.phase for h in k.history))
            for k in b.tasks]


def drones_of(vehicles: list[fleet_pb2.VehicleInfo], telem: dict[str, fleet_pb2.Telemetry],
              frame: LocalFrame) -> list[DroneState]:
    out = []
    for v in vehicles:
        if v.role != "delivery":
            continue
        t = telem.get(v.callsign)
        if t is None or not t.connected:
            continue
        try:
            pos = frame.to_en(LatLon(t.lat_deg, t.lon_deg))
        except ValueError:
            continue
        out.append(DroneState(callsign=v.callsign, pos=pos, connected=t.connected, healthy=t.health != "UNUSABLE",
                              battery_pct=float(t.battery_pct), kits=v.kit_slots, busy=False))
    return out


def published_of(b: targets_pb2.Board) -> list[PublishTarget]:
    return [PublishTarget(target_id=t.id, lat=t.lat_deg, lon=t.lon_deg, sigma_m=t.sigma_m, status=t.status,
                          n_obs=t.n_obs, confidence=t.confidence, note=t.note, task_id=t.task_id) for t in b.targets]


class Runner:
    def __init__(self, core: CoreApi, planner: MissionPlanner) -> None:
        self.core = core
        self.planner = planner

    def start(self) -> None:
        self.planner.adopt(published_of(self.core.board()))

    def step(self) -> None:
        b = self.core.board()
        drones = drones_of(self.core.vehicles(), self.core.telemetry(), self.planner.frame)
        for d in self.planner.tick(reports_of(b), tasks_of(b), drones, b.auto_dispatch):
            self._dispatch(d)
        for a in self.planner.publish():
            self.core.upsert_target(targets_pb2.Target(
                id=a.target_id, lat_deg=a.lat, lon_deg=a.lon, sigma_m=a.sigma_m, status=a.status, n_obs=a.n_obs,
                confidence=a.confidence, note=a.note, task_id=a.task_id))

    def _dispatch(self, a: Dispatch) -> None:
        try:
            task_id = self.core.dispatch(a.vehicle, a.lat, a.lon, a.target_id, a.drop_alt_m, a.expiry_s)
        except DispatchRefused as err:
            self.planner.dispatch_result(a.target_id, a.vehicle, None, str(err))
            return
        logger.info("dispatched", extra={"target_id": a.target_id, "vehicle": a.vehicle, "task_id": task_id})
        self.planner.dispatch_result(a.target_id, a.vehicle, task_id)
