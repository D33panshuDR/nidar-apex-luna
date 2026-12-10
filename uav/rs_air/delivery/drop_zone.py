"""Drop-zone check: is it safe to release here, right now?

Called by :class:`~rs_air.delivery.behaviour.DeliveryBehaviour` once the drone has settled over the drop point,
just before the release. A check could use a downward camera or rangefinder to confirm that nobody is directly
below and the ground is where it should be.

Implementations (``delivery.drop_zone_check`` in air.yaml):

* ``none`` -> :class:`NoDropZoneCheck`: no sensor; always clear. This is what flies today.
* ``stub`` -> :class:`StubDropZoneCheck`: placeholder for a real check; never healthy, so the drone refuses
  tasks (NOT_READY) instead of flying to a drop it could not verify.

See docs/how-to/work-on-delivery.md.
"""

from __future__ import annotations

import logging
from typing import Protocol

from rs_common.geo import EN

from ..fc.base import FcState

logger = logging.getLogger(__name__)


class DropZoneCheck(Protocol):
    @property
    def ok(self) -> bool:
        """True when the check can run (sensor up). False makes the drone refuse new tasks."""
        ...

    def clear(self, fcs: FcState, drop: EN) -> bool | None:
        """True = release now; False = not safe; None = cannot tell. Anything but True holds the release.

        Called every agent tick (20 Hz) while the drone is settled over ``drop``; keep it fast. A held release
        ends in a step timeout (``delivery.step_timeout_s``) and the task is aborted, so the drone never waits
        forever over a person.
        """
        ...


class NoDropZoneCheck:
    """No drop-zone sensor fitted: always clear (the settle rules in DeliveryConfig still apply)."""

    @property
    def ok(self) -> bool:
        return True

    def clear(self, fcs: FcState, drop: EN) -> bool | None:
        return True


class StubDropZoneCheck:
    """Placeholder for a real drop-zone check: never healthy, never clear (fail closed)."""

    def __init__(self) -> None:
        logger.warning("drop-zone check stub in use: the drone will refuse delivery tasks")

    @property
    def ok(self) -> bool:
        return False

    def clear(self, fcs: FcState, drop: EN) -> bool | None:
        return None
