"""Glue from a real camera and detector to the survey loop's :data:`~rs_air.geotag.survey.FrameSource`.

Per call: grab the newest frame, drop it if it is too old for the pose we are given, run the detector, and project
each confident pixel detection to the ground with :func:`~rs_air.geotag.projection.ground_fix`.
"""

from __future__ import annotations

import logging
from collections.abc import Callable

from .camera import Camera
from .detector import Detector
from .projection import CameraModel, Pose, PoseUncertainty, ground_fix
from .tracker import FrameDetection

logger = logging.getLogger(__name__)


class CameraFrameSource:
    """Camera + detector + ground projection, callable with the current pose.

    The pose passed in is the flight controller's latest; frames older than ``max_frame_age_s`` are dropped
    because their pose has moved on. (A pose buffer interpolated at ``Frame.t_capture`` would remove this limit.)

    Args:
        camera: frame source.
        detector: person detector.
        cam: intrinsics and mount, from ``config.camera``; frames of another size are refused.
        unc: pose and pixel uncertainty for each fix's sigma.
        clock: the agent's monotonic clock, seconds (same clock as ``Frame.t_capture``).
        max_off_nadir_deg: pixels further from straight down than this are not projected.
        min_confidence: detections below this are ignored.
        max_frame_age_s: frames older than this when grabbed are dropped.
    """

    def __init__(self, camera: Camera, detector: Detector, cam: CameraModel, unc: PoseUncertainty,
                 clock: Callable[[], float], max_off_nadir_deg: float = 55.0, min_confidence: float = 0.3,
                 max_frame_age_s: float = 0.3) -> None:
        self.camera = camera
        self.detector = detector
        self.cam = cam
        self.unc = unc
        self.clock = clock
        self.max_off_nadir_deg = max_off_nadir_deg
        self.min_confidence = min_confidence
        self.max_frame_age_s = max_frame_age_s
        self.frames = 0
        self.stale_frames = 0
        self.detections = 0
        self.size_mismatch = False

    @property
    def ok(self) -> bool:
        return self.camera.ok and self.detector.ok and not self.size_mismatch

    def __call__(self, pose: Pose) -> list[FrameDetection]:
        frame = self.camera.grab()
        if frame is None:
            return []
        if (frame.width_px, frame.height_px) != (self.cam.cfg.width_px, self.cam.cfg.height_px):
            if not self.size_mismatch:
                logger.error("frame size does not match config.camera; not projecting",
                             extra={"frame": f"{frame.width_px}x{frame.height_px}",
                                    "config": f"{self.cam.cfg.width_px}x{self.cam.cfg.height_px}"})
            self.size_mismatch = True
            return []
        self.size_mismatch = False
        age = self.clock() - frame.t_capture
        if age > self.max_frame_age_s:
            self.stale_frames += 1
            logger.debug("stale frame dropped", extra={"seq": frame.seq, "age_s": round(age, 3)})
            return []
        self.frames += 1
        out: list[FrameDetection] = []
        for d in self.detector.detect(frame):
            if d.conf < self.min_confidence:
                continue
            if not (0 <= d.u < frame.width_px and 0 <= d.v < frame.height_px):
                continue
            fix = ground_fix(self.cam, d.u, d.v, pose, self.unc, self.max_off_nadir_deg)
            if fix is not None:
                out.append(FrameDetection(fix.pos, fix.sigma_m, d.conf))
        self.detections += len(out)
        return out
