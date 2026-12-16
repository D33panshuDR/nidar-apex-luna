"""Survey role: detect people, geotag them, and report tracks to the GCS.

Each detection frame (``camera.detect_fps``) takes the FC pose, runs the detector, projects every hit to
the ground (:func:`.projection.ground_fix`), and feeds the multi-frame :class:`.tracker.LocalTracker`.
Tracks that qualify (or improve) become ``RS_TARGET_REPORT`` messages. A report is re-sent until the GCS
acknowledges it with ``RS_TARGET_ACK`` (at most ``MAX_TRIES`` times).

The frame source is pluggable (``survey.detector`` in air.yaml):

* ``sim``: :class:`.sim_detector.SimDetector` projects configured ground-truth targets through the camera model
  with pose noise (SITL);
* ``pipeline``: :class:`.pipeline_source.PipelineFrameSource`: detections and capture-time pose from the scout's
  ``nidar_pipeline`` (``uav/edge``, TensorRT on the Jetson) over local UDP. This is the real-drone source;
* ``camera``: :class:`.camera_source.CameraFrameSource` = a :class:`.camera.Camera` + a :class:`.detector.Detector`
  + ground projection. Both are stubs today (no frames, health "detector ✗"); see docs/how-to/work-on-geotagging.md;
* ``none``: no geotagging.
"""

from __future__ import annotations

import logging
import math
import random
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from rs_common.config import AirConfig
from rs_common.geo import LatLon, LocalFrame

from ..fc.base import FcState
from .camera import StubCamera
from .camera_source import CameraFrameSource
from .detector import StubDetector
from .pipeline_source import PipelineFrameSource, bind_udp
from .projection import CameraModel, Pose, PoseUncertainty
from .sim_detector import DetectorModel, SimDetector, SimFrameSource, SimTarget
from .tracker import FrameDetection, LocalTracker, Track

logger = logging.getLogger(__name__)



class FrameSource(Protocol):
    """Pose in, ground detections out: one camera frame through detector and projection."""

    @property
    def ok(self) -> bool:
        """Healthy (camera and detector working); drives the DETECTOR bit of RS_MODULE_STATUS."""
        ...

    def __call__(self, pose: Pose) -> list[FrameDetection]: ...

MAX_TRIES = 5            # only for the "still not acknowledged" warning: reports are never given up
STATS_EVERY_S = 10.0
RETRY_S = 2.0
MAX_RESENDS_PER_STEP = 10


@dataclass(frozen=True, slots=True)
class TargetReport:
    report_seq: int
    track_id: int
    pos: LatLon
    sigma_m: float
    confidence: float
    n_obs: int
    multiplicity: int
    observed_unix_s: float


ReportSink = Callable[[TargetReport], None]


@dataclass
class _Pending:
    report: TargetReport
    sent_at: float
    tries: int


def make_frame_source(cfg: AirConfig, frame: LocalFrame, clock: Callable[[], float],
                      unix_time: Callable[[], float] = time.time) -> FrameSource | None:
    """Build the configured frame source, or None when ``survey.detector`` is ``none``.

    Args:
        cfg: air.yaml; ``survey.detector`` picks the source.
        frame: local frame for simulated targets and for the pipeline's lat/lon poses.
        clock: the agent's monotonic clock (frame-age checks of the camera source).
        unix_time: wall clock (the pipeline stamps frames with the host's realtime clock).
    """
    s = cfg.survey
    if s.detector == "none":
        return None
    cam = CameraModel(cfg.camera)
    if s.detector == "pipeline":
        logger.info("detector: nidar_pipeline over UDP", extra={"listen": s.pipeline_listen})
        return PipelineFrameSource(cam, frame, PoseUncertainty(), bind_udp(s.pipeline_listen), unix_time,
                                   classes=s.pipeline_classes, contact_point=s.contact_point,
                                   max_off_nadir_deg=s.max_off_nadir_deg, min_confidence=s.min_confidence,
                                   max_age_s=s.pipeline_max_age_s, stale_s=s.pipeline_stale_s)
    if s.detector == "camera":
        # Swap the stubs for a real driver and model here (see docs/how-to/work-on-geotagging.md).
        return CameraFrameSource(StubCamera(cfg.camera), StubDetector(), cam, PoseUncertainty(), clock,
                                 max_off_nadir_deg=s.max_off_nadir_deg, min_confidence=s.min_confidence,
                                 max_frame_age_s=s.max_frame_age_s)
    det = SimDetector(cam, DetectorModel(), PoseUncertainty(), seed=s.sim_seed, max_off_nadir_deg=s.max_off_nadir_deg)
    return SimFrameSource(det, [SimTarget(frame.to_en(LatLon(t.lat, t.lon))) for t in s.sim_targets])


class SurveyBehaviour:
    def __init__(self, cfg: AirConfig, frame: LocalFrame, source: FrameSource | None, send: ReportSink,
                 unix_time: Callable[[], float], gcs_ok: Callable[[], bool] | None = None,
                 seq_start: int | None = None) -> None:
        """``gcs_ok``: True while the GCS is heard; reports are only re-sent then (None = always, for tests).

        ``seq_start``: first report sequence number (tests). Default: random per run. The GCS drops a report whose
        (scout, report_seq) it has seen, so a restarted rs_air counting from 1 again would have its first reports
        acknowledged and then silently discarded as duplicates of the previous run's."""
        self.gcs_ok = gcs_ok
        self.cfg = cfg
        self.frame = frame
        self.source = source
        self.send = send
        self.unix_time = unix_time
        self.tracker = LocalTracker()
        self._period = 1.0 / cfg.camera.detect_fps
        self._next_frame = 0.0
        self._next_stats = 0.0
        self._seq = random.SystemRandom().randrange(1, 1 << 30) if seq_start is None else seq_start
        self.pending: dict[int, _Pending] = {}
        self.frames = 0
        self.reports_sent = 0

    @property
    def detector_ok(self) -> bool:
        return self.source is not None and self.source.ok

    def step(self, fcs: FcState, now: float) -> None:
        self._retry(now)
        stats = getattr(self.source, "stats", None)
        if stats is not None and now >= self._next_stats:
            self._next_stats = now + STATS_EVERY_S   # a line for the field log: why frames are (not) projected
            logger.info("detector stats", extra=stats())
        if self.source is None:
            return
        if not getattr(self.source, "paced", False):   # a source that sets its own pace is asked on every tick
            if now < self._next_frame:
                return
            self._next_frame = now + self._period
        if not (fcs.connected and fcs.armed and fcs.alt_m >= self.cfg.survey.min_alt_m):
            return
        pose = Pose(fcs.pos.e, fcs.pos.n, fcs.alt_m, fcs.roll_rad, fcs.pitch_rad, math.radians(fcs.heading_deg),
                    fcs.gs_mps)
        dets = self.source(pose)
        self.frames += 1
        self.tracker.update(dets, now)
        for tr in self.tracker.due_reports(now):
            self._report(tr, now)

    def on_ack(self, report_seq: int, target_id: int, state: int) -> None:
        p = self.pending.pop(report_seq, None)
        if p is not None:
            logger.info("target report acknowledged",
                        extra={"report_seq": report_seq, "track_id": p.report.track_id, "target_id": target_id,
                               "state": state})

    def _report(self, tr: Track, now: float) -> None:
        self._seq += 1
        r = TargetReport(report_seq=self._seq, track_id=tr.track_id, pos=self.frame.to_latlon(tr.pos),
                         sigma_m=tr.sigma_m, confidence=tr.conf_max, n_obs=tr.n_obs, multiplicity=tr.multiplicity,
                         observed_unix_s=self.unix_time())
        # A newer report for the same track supersedes any unacknowledged older one.
        for seq in [s for s, p in self.pending.items() if p.report.track_id == tr.track_id]:
            del self.pending[seq]
        self.pending[r.report_seq] = _Pending(r, now, 1)
        logger.info("target report", extra={"report_seq": r.report_seq, "track_id": r.track_id,
                                            "lat": r.pos.lat, "lon": r.pos.lon, "sigma_m": round(r.sigma_m, 2),
                                            "n_obs": r.n_obs})
        self.reports_sent += 1
        self.send(r)

    def _retry(self, now: float) -> None:
        """Re-send unacknowledged reports until the GCS acknowledges them, however long that takes.

        A report is never given up: a person found while the network was down must still reach the GCS when it comes
        back. While the GCS is not heard nothing is sent (the pending reports just wait); when it is heard again the
        backlog goes out at most ``MAX_RESENDS_PER_STEP`` per step, oldest first, so a returning link is not flooded.
        """
        if not self.pending or (self.gcs_ok is not None and not self.gcs_ok()):
            return
        due = sorted((p for p in self.pending.values() if now - p.sent_at >= RETRY_S), key=lambda p: p.sent_at)
        for p in due[:MAX_RESENDS_PER_STEP]:
            p.tries += 1
            p.sent_at = now
            if p.tries in (MAX_TRIES, 10 * MAX_TRIES):
                logger.warning("target report still not acknowledged", extra={"report_seq": p.report.report_seq,
                                                                              "tries": p.tries, "pending": len(self.pending)})
            self.send(p.report)
