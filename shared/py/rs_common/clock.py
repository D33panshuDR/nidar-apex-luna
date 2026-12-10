"""Time sources.

Every module takes a :class:`Clock` instead of calling ``time`` directly, so the
whole system can run in virtual time (tests, simulation) or real time (field).

Two time scales are used:

* ``monotonic()`` — local, never jumps; used for timeouts and rates.
* ``mission_time()`` — seconds since the mission epoch T0 (GPS time). All nodes
  agree on it to within a few milliseconds; it is carried in LoRa frames
  and drives the LoRa schedule.
"""

from __future__ import annotations

import time
from typing import Protocol


class Clock(Protocol):
    def monotonic(self) -> float: ...

    def mission_time(self) -> float: ...


class VirtualClock:
    """Manually advanced clock. Monotonic and mission time move together.

    ``mission_offset`` lets a test model a node whose mission clock is skewed.
    """

    def __init__(self, start: float = 0.0, mission_offset: float = 0.0) -> None:
        self._t = start
        self.mission_offset = mission_offset

    def monotonic(self) -> float:
        return self._t

    def mission_time(self) -> float:
        return self._t + self.mission_offset

    def advance(self, dt: float) -> None:
        if dt < 0:
            raise ValueError("virtual time cannot go backwards")
        self._t += dt

    def set(self, t: float) -> None:
        if t < self._t:
            raise ValueError("virtual time cannot go backwards")
        self._t = t


class SystemClock:
    """Real clock. Mission time = GPS-disciplined UNIX time minus T0.

    ``set_offset`` is fed by the FCI (from MAVLink ``SYSTEM_TIME``) or by the GCS
    RTK receiver, so mission time follows GPS rather than the host's NTP clock.
    """

    def __init__(self, t0_unix: float = 0.0) -> None:
        self.t0_unix = t0_unix
        self._offset = time.time() - time.monotonic()
        self.time_ok = False

    def monotonic(self) -> float:
        return time.monotonic()

    def mission_time(self) -> float:
        return time.monotonic() + self._offset - self.t0_unix

    def set_offset(self, gps_unix_minus_monotonic: float) -> None:
        self._offset = gps_unix_minus_monotonic
        self.time_ok = True
