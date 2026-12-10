"""Camera seam of the survey pipeline: where image frames come from.

A :class:`Camera` hands out the newest frame with the time it was captured. Everything downstream (detector,
ground projection, tracker) is camera-agnostic. :class:`StubCamera` is the placeholder used by
``survey.detector: camera`` until a real driver exists; it produces no frames and reports itself unhealthy, so
the drone's ``RS_MODULE_STATUS`` shows "detector ✗" instead of the agent crashing.

To add a driver, implement the :class:`Camera` protocol in a new module (for example ``camera_v4l2.py``) and
select it in :func:`rs_air.geotag.survey.make_frame_source`. See docs/how-to/work-on-geotagging.md.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass
from typing import Protocol

import numpy as np
import numpy.typing as npt
from rs_common.config import CameraConfig

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class Frame:
    """One image as the detector sees it.

    Attributes:
        image: H x W x 3 uint8 (RGB) or H x W (grey). Never modified downstream.
        t_capture: capture (mid-exposure) time on the agent's monotonic clock, seconds. The pose used to project
            detections must be the pose at this time, so take it from the driver's timestamp, not from when
            ``grab`` returned.
        seq: increasing frame counter from the driver; gaps mean dropped frames.
    """

    image: npt.NDArray[np.uint8]
    t_capture: float
    seq: int

    @property
    def width_px(self) -> int:
        return int(self.image.shape[1])

    @property
    def height_px(self) -> int:
        return int(self.image.shape[0])


class Camera(Protocol):
    """A frame source the survey loop polls at ``camera.detect_fps``."""

    @property
    def ok(self) -> bool:
        """True while the camera delivers frames (opened, streaming, no recent errors)."""
        ...

    def grab(self) -> Frame | None:
        """Return the newest frame not handed out before, or None if there is none yet.

        Must not block for longer than a few milliseconds: the agent loop runs at 20 Hz and also drives the
        heartbeats. Drivers that block on I/O run a capture thread and keep only the latest frame.
        """
        ...

    def close(self) -> None:
        """Release the device. Called once at shutdown."""
        ...


class StubCamera:
    """Placeholder :class:`Camera`: no frames, never healthy. Replace with a real driver.

    A real driver must:
      * deliver frames at the size in ``config.camera`` (``width_px`` x ``height_px``), since the projection uses
        those intrinsics;
      * timestamp each frame at capture on ``time.monotonic()`` (the clock the agent uses);
      * keep only the newest frame, so a slow detector never processes stale images.
    """

    def __init__(self, cfg: CameraConfig) -> None:
        self.cfg = cfg
        logger.warning("camera stub in use: no frames will be produced",
                       extra={"width_px": cfg.width_px, "height_px": cfg.height_px})

    @property
    def ok(self) -> bool:
        return False

    def grab(self) -> Frame | None:
        return None

    def close(self) -> None:
        return None
