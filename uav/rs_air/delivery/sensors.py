"""Kit-presence sensing: is there a kit in slot N?

:class:`SlotSensors` is what :class:`~rs_air.delivery.payload.PayloadController` reads. With feedback it confirms a
release when the slot reads empty, and it never fires a slot that does not read "present". A sensor that cannot
be read must return None (unknown), never True: unknown slots are not used (fail closed).

Implementations (``delivery.kit_sensors`` in air.yaml):

* ``none`` -> :class:`OpenLoopSensors`: no sensors fitted; a slot counts as loaded until it has been fired.
* ``stub`` -> :class:`StubSlotSensors`: placeholder for a real sensor driver; every slot reads unknown, so the
  drone has no usable kits and refuses tasks (NO_KITS). Replace it with a driver (for example GPIO limit switches).

See docs/how-to/work-on-delivery.md.
"""

from __future__ import annotations

import logging
from typing import Protocol

logger = logging.getLogger(__name__)


class SlotSensors(Protocol):
    @property
    def has_feedback(self) -> bool:
        """True if :meth:`present` reflects the real slot state (enables release confirmation)."""
        ...

    def present(self, slot: int) -> bool | None:
        """True = kit in slot, False = empty, None = cannot tell (treated as unusable)."""
        ...


class OpenLoopSensors:
    """No presence sensors fitted: a slot counts as loaded until it has been fired."""

    has_feedback = False

    def present(self, slot: int) -> bool | None:
        return True


class StubSlotSensors:
    """Placeholder for a kit-presence driver: every slot reads unknown (fail closed).

    A real driver must:
      * return True/False from the switch or beam-break of each slot, and None on any read error;
      * be fast (called several times per agent tick), so read hardware in the background if it is slow;
      * debounce: a kit swinging during the release must not read "present" again.
    """

    has_feedback = True

    def __init__(self) -> None:
        logger.warning("kit sensor stub in use: every slot reads unknown, no kits are usable")

    def present(self, slot: int) -> bool | None:
        return None
