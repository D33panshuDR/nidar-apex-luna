"""rs_air agent: the tick loop that ties the FC, the GCS link and the role module together.

Per tick (``tick_hz``):

1. ``fc.poll()`` - drains FC messages (and, through the link's pump, GCS messages);
2. the role module steps (survey: detect/track/report; delivery: task state machine);
3. periodic sends: companion HEARTBEAT to the FC (1 Hz), ``RS_MODULE_STATUS`` and the Wi-Fi level to the GCS
   (``status_hz``),
   and ``RS_DELIVERY_STATUS`` (1 Hz while a task is active, plus on every phase change).

The agent holds no I/O of its own: the FC, link, store and clocks are injected, so tests drive it with
fakes and a virtual clock.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from typing import Any

from rs_common.config import AirConfig, FleetVehicle
from rs_common.geo import LatLon, LocalFrame
from rs_common.protocol import (
    RS_AIR_VERSION,
    WIFI_RSSI_NAME,
    AirRole,
    DeliveryAction,
    DeliveryPhase,
    DeliveryReason,
    Health,
    ModuleId,
    deg_to_e7,
    e7_to_deg,
    new_mavlink,
)

from .delivery.behaviour import DeliveryBehaviour, DeliveryTask
from .delivery.hardware import DeliveryHardware
from .delivery.payload import PayloadController
from .fc.base import FcState, FlightController
from .geotag.pipeline_supervisor import PipelineSupervisor
from .geotag.survey import FrameSource, SurveyBehaviour, TargetReport
from .link import GcsLink
from .store import StateStore

logger = logging.getLogger(__name__)

GCS_HEARD_S = 3.0


class Agent:
    def __init__(self, vehicle: FleetVehicle, cfg: AirConfig, frame: LocalFrame, fc: FlightController,
                 link: GcsLink, store: StateStore, clock: Callable[[], float], unix_time: Callable[[], float],
                 frame_source: FrameSource | None = None, hardware: DeliveryHardware | None = None,
                 wifi_dbm: Callable[[], float | None] | None = None,
                 survey_supervisor: PipelineSupervisor | None = None) -> None:
        self.vehicle = vehicle
        self.cfg = cfg
        self.frame = frame
        self.fc = fc
        self.link = link
        self.clock = clock
        self.wifi_dbm = wifi_dbm
        self.role = AirRole.SURVEY if vehicle.role == "scout" else AirRole.DELIVERY
        self._enc = new_mavlink(vehicle.sysid)
        self._started = clock()
        self._next_hb = 0.0
        self._next_status = 0.0
        self._next_delivery_status = 0.0
        self.survey_supervisor = survey_supervisor
        self.survey: SurveyBehaviour | None = None
        self.delivery: DeliveryBehaviour | None = None
        if self.role is AirRole.SURVEY:
            self.survey = SurveyBehaviour(cfg, frame, frame_source, self._send_report, unix_time,
                                         gcs_ok=lambda: clock() - link.last_gcs_rx < GCS_HEARD_S)
        else:
            if hardware is None:
                raise ValueError("delivery role needs delivery hardware")
            payload = PayloadController(vehicle.kits, hardware.mechanism, hardware.sensors, store,
                                        cfg.delivery.release_confirm_s)
            self.delivery = DeliveryBehaviour(fc, payload, cfg.delivery, self._send_delivery_status,
                                              hardware.drop_zone)
        link.on_gcs_message(self._on_gcs)
        logger.info("rs_air started", extra={"callsign": vehicle.callsign, "sysid": vehicle.sysid,
                                             "role": self.role.name})

    # ------------------------------------------------------------ loop
    def tick(self) -> None:
        self.fc.poll()
        now = self.clock()
        fcs = self.fc.state()
        if self.survey_supervisor is not None:
            self.survey_supervisor.tick(now)
        if self.survey is not None:
            self.survey.step(fcs, now)
        if self.delivery is not None:
            self.delivery.step(fcs, now)
        if now >= self._next_hb:
            self._next_hb = now + 1.0
            self.fc.companion_heartbeat()
        if now >= self._next_status:
            self._next_status = now + 1.0 / self.cfg.status_hz
            self._send_module_status(fcs, now)
        if self.delivery is not None and self.delivery.task is not None and now >= self._next_delivery_status:
            self._send_delivery_status(self.delivery.task.task_id, self.delivery.phase, self.delivery.reason)

    def health(self, fcs: FcState, now: float) -> Health:
        h = Health(0)
        if fcs.connected:
            h |= Health.FC_LINK
        if now - self.link.last_gcs_rx < GCS_HEARD_S:
            h |= Health.GCS_HEARD
        if self.survey is not None and self.survey.detector_ok:
            h |= Health.DETECTOR
        if self.delivery is not None and self.delivery.ready:
            h |= Health.PAYLOAD
        return h

    # ------------------------------------------------------------ GCS -> air
    def _on_gcs(self, msg: Any) -> None:  # Any: pymavlink message fields are dynamic attributes
        t = msg.get_type()
        now = self.clock()
        if t == "RS_DELIVERY_TASK" and msg.target_system == self.vehicle.sysid:
            if self.delivery is None:
                logger.warning("delivery task sent to a survey drone", extra={"task_id": msg.task_id})
                self._send_delivery_status(msg.task_id, DeliveryPhase.REJECTED, DeliveryReason.NOT_READY)
                return
            if msg.action == DeliveryAction.ABORT:
                logger.info("abort requested", extra={"task_id": msg.task_id})
                self.delivery.abort(msg.task_id, now)
                return
            task = DeliveryTask(task_id=msg.task_id, target_id=msg.target_id,
                                drop=self.frame.to_en(LatLon(e7_to_deg(msg.lat), e7_to_deg(msg.lon))),
                                drop_alt_m=msg.drop_alt_dm / 10.0, cruise_alt_m=msg.cruise_alt_dm / 10.0,
                                expiry_s=float(msg.expiry_s), slot=None if msg.slot == 255 else msg.slot)
            logger.info("delivery task received", extra={"task_id": task.task_id, "target_id": task.target_id})
            self.delivery.start(task, self.fc.state(), now)
        elif t == "RS_MODULE_COMMAND" and msg.target_system == self.vehicle.sysid:
            self._on_module_command(msg, now)
        elif t == "RS_TARGET_ACK" and msg.target_system == self.vehicle.sysid and self.survey is not None:
            self.survey.on_ack(msg.report_seq, msg.target_id, msg.state)

    def _on_module_command(self, msg: Any, now: float) -> None:
        """The operator's Start/Stop of the survey pipeline. Idempotent: the GCS re-sends it until our status shows it."""
        if msg.module != ModuleId.SURVEY_PIPELINE or self.survey is None:
            logger.warning("module command not applicable to this drone", extra={"module_id": msg.module, "role": self.role.name})
            return
        if self.survey_supervisor is None:
            logger.warning("survey pipeline is not supervised by rs_air (survey.supervise_pipeline is false): "
                           "command ignored", extra={"enable": msg.enable, "cmd_seq": msg.cmd_seq})
            return
        if bool(msg.enable) != self.survey_supervisor.wanted:
            logger.info("survey pipeline command", extra={"enable": bool(msg.enable), "cmd_seq": msg.cmd_seq})
        self.survey_supervisor.set_wanted(bool(msg.enable), now)

    # ------------------------------------------------------------ air -> GCS
    def _send_report(self, r: TargetReport) -> None:
        self.link.send(self._enc.rs_target_report_encode(
            round(r.observed_unix_s * 1e6), deg_to_e7(r.pos.lat), deg_to_e7(r.pos.lon), r.report_seq,
            min(65535, round(r.sigma_m * 100)), max(0, min(100, round(r.confidence * 100))),
            max(1, min(255, r.multiplicity)), 0, r.track_id & 0xFFFF, min(255, r.n_obs)))

    def _send_delivery_status(self, task_id: int, phase: DeliveryPhase, reason: DeliveryReason) -> None:
        self._next_delivery_status = self.clock() + 1.0
        kits = self.delivery.payload.kits_mask if self.delivery is not None else 0
        self.link.send(self._enc.rs_delivery_status_encode(task_id, int(phase), kits, int(reason)))

    def _send_module_status(self, fcs: FcState, now: float) -> None:
        if self.delivery is not None:
            state = int(self.delivery.phase)
        else:   # survey: bit 0 = switched on by the operator (memory only), bit 1 = the pipeline process is running
            state = self.survey_supervisor.state() if self.survey_supervisor is not None else 0
        self.link.send(self._enc.rs_module_status_encode(int(now - self._started), RS_AIR_VERSION, int(self.role),
                                                         int(self.health(fcs, now)), state))
        level = self.wifi_dbm() if self.wifi_dbm is not None else None
        if level is not None:
            self.link.send(self._enc.named_value_float_encode(round((now - self._started) * 1000), WIFI_RSSI_NAME.encode(), level))
