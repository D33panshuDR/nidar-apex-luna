"""Detector seam of the survey pipeline: find people in one image.

A :class:`Detector` turns a :class:`~rs_air.geotag.camera.Frame` into pixel detections. It knows nothing about
pose, geography or tracking: :class:`~rs_air.geotag.camera_source.CameraFrameSource` projects the pixels to the
ground and the tracker merges them over frames. :class:`StubDetector` is the placeholder used until a real model
is integrated; it finds nothing and reports itself unhealthy.

See docs/how-to/work-on-geotagging.md for how to add a model.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Protocol

from .camera import Frame

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class PixelDetection:
    """One person in one image.

    Attributes:
        u: horizontal pixel of the person's ground contact point (box centre is fine from nadir), 0 = left edge.
        v: vertical pixel, 0 = top edge.
        conf: detector confidence, 0..1.
        box_w_px: box width, for logs and future filtering (0 if unknown).
        box_h_px: box height (0 if unknown).
    """

    u: float
    v: float
    conf: float
    box_w_px: float = 0.0
    box_h_px: float = 0.0


class Detector(Protocol):
    """Person detector run on every frame the survey loop takes."""

    @property
    def ok(self) -> bool:
        """True when the model is loaded and the last inference succeeded."""
        ...

    def detect(self, frame: Frame) -> list[PixelDetection]:
        """Find people in ``frame``. Return [] for an empty scene; raise only for a broken model.

        Runs on the agent loop at ``camera.detect_fps``, so a model slower than about 1/detect_fps seconds must
        run in a worker and return the latest finished result instead.
        """
        ...


class StubDetector:
    """Placeholder :class:`Detector`: finds nothing, never healthy. Replace with a real model."""

    def __init__(self) -> None:
        logger.warning("detector stub in use: no people will be detected")

    @property
    def ok(self) -> bool:
        return False

    def detect(self, frame: Frame) -> list[PixelDetection]:
        return []
