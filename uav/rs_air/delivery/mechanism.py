"""Release mechanism: what physically lets a kit go.

:class:`ReleaseMechanism` is driven by :class:`~rs_air.delivery.payload.PayloadController`, which already handles
write-ahead persistence, slot order, confirmation and retries; a mechanism only moves hardware.

Implementations (``delivery.release`` in air.yaml):

* ``servo`` -> :class:`ServoRelease`: one flight-controller servo output per slot (``DO_SET_SERVO``), PWM values
  from ``fleet.yaml`` ``kits``. This is what flies today.
* ``stub`` -> :class:`StubRelease`: placeholder for another mechanism (winch, companion GPIO, smart hook). It is
  never healthy, so no slot is usable and nothing is ever fired.

See docs/how-to/work-on-delivery.md.
"""

from __future__ import annotations

import logging
from typing import Protocol

from rs_common.config import KitSlot

from ..fc.base import FlightController

logger = logging.getLogger(__name__)


class ReleaseMechanism(Protocol):
    @property
    def ok(self) -> bool:
        """True when the mechanism can be commanded. False makes every slot unusable (the drone refuses tasks)."""
        ...

    def release(self, slot: int) -> None:
        """Start releasing ``slot``. Return at once; the controller polls the sensors and calls :meth:`lock`."""
        ...

    def lock(self, slot: int) -> None:
        """Return ``slot`` to its locked/stowed position (after a release, or before a retry)."""
        ...


class ServoRelease:
    """One FC servo output per slot: release PWM to open, locked PWM to close."""

    def __init__(self, slots: tuple[KitSlot, ...], fc: FlightController) -> None:
        self.slots = {k.slot: k for k in slots}
        self.fc = fc

    @property
    def ok(self) -> bool:
        return True

    def release(self, slot: int) -> None:
        k = self.slots[slot]
        self.fc.set_servo(k.servo_channel, k.release_pwm)

    def lock(self, slot: int) -> None:
        k = self.slots[slot]
        self.fc.set_servo(k.servo_channel, k.locked_pwm)


class StubRelease:
    """Placeholder for a non-servo mechanism: never healthy, never moves anything.

    A real mechanism must:
      * return from :meth:`release` and :meth:`lock` without blocking the agent loop;
      * report ``ok`` False while it cannot act (driver error, no power), so the drone refuses tasks;
      * for slow mechanisms (a winch), raise ``delivery.release_confirm_s`` to cover the lowering time.
    """

    def __init__(self) -> None:
        logger.warning("release mechanism stub in use: no slot can be fired")

    @property
    def ok(self) -> bool:
        return False

    def release(self, slot: int) -> None:
        logger.error("release requested from the stub mechanism; nothing moved", extra={"slot": slot})

    def lock(self, slot: int) -> None:
        return None
