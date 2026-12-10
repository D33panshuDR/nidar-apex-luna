"""Payload controller: independent kit slots, one release per slot (ported from rescueswarm v1).

Hardware sits behind two seams: :mod:`.mechanism` moves the release (FC servo today) and :mod:`.sensors` says
whether a slot still holds a kit.

Rules:

* **write-ahead** - the fired slot and the task are persisted *before* the servo is driven, so a reboot
  never fires a slot twice;
* **confirm** - with sensors, the slot must read "empty" within ``confirm_s``; otherwise one retry, then
  FAILED and the slot is marked bad. Without sensors (:class:`OpenLoopSensors`) the release is assumed
  after ``confirm_s`` and the outcome says so (``RELEASED_UNCONFIRMED``);
* **order** - alternate sides (0, n-1, 1, ...) to keep the centre of gravity near the middle.

Sensor failure never means "kit present": a sensor that cannot be read reports ``None`` (unknown) and that
slot is not used.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from rs_common.config import KitSlot

from ..store import StateStore
from .mechanism import ReleaseMechanism
from .sensors import SlotSensors


class ReleaseOutcome(str, Enum):
    PENDING = "PENDING"
    RELEASED = "RELEASED"
    RELEASED_UNCONFIRMED = "RELEASED_UNCONFIRMED"
    FAILED = "FAILED"


@dataclass
class _Release:
    slot: int
    task_id: int
    started: float
    retried: bool = False


class PayloadController:
    def __init__(self, slots: tuple[KitSlot, ...], mechanism: ReleaseMechanism, sensors: SlotSensors,
                 store: StateStore, confirm_s: float = 1.0) -> None:
        self.slots = {k.slot: k for k in slots}
        self.mechanism = mechanism
        self.sensors = sensors
        self.store = store
        self.confirm_s = confirm_s
        d = store.load("payload")
        if d is None and "payload" in store.corrupt:
            # Unknown history: every slot may already have been fired.
            d = {"fired": sorted(self.slots), "bad": [], "released_tasks": []}
        d = d or {"fired": [], "bad": [], "released_tasks": []}
        self.fired: set[int] = set(d["fired"])
        self.bad: set[int] = set(d["bad"])
        self.released_tasks: set[int] = set(d["released_tasks"])
        self._active: _Release | None = None

    def _persist(self) -> None:
        self.store.save("payload", {"fired": sorted(self.fired), "bad": sorted(self.bad),
                                    "released_tasks": sorted(self.released_tasks)})

    def _order(self) -> list[int]:
        ids = sorted(self.slots)
        out: list[int] = []
        lo, hi = 0, len(ids) - 1
        while lo <= hi:
            out.append(ids[lo])
            if hi != lo:
                out.append(ids[hi])
            lo, hi = lo + 1, hi - 1
        return out

    def _usable(self, s: int) -> bool:
        return (self.mechanism.ok and s not in self.fired and s not in self.bad
                and self.sensors.present(s) is True)

    @property
    def kits_mask(self) -> int:
        """Bitmask of loaded, usable slots (wire field ``kits``)."""
        return sum(1 << s for s in self.slots if self._usable(s))

    @property
    def kits(self) -> int:
        return sum(1 for s in self.slots if self._usable(s))

    @property
    def releasing(self) -> bool:
        return self._active is not None

    def next_slot(self, preferred: int | None = None) -> int | None:
        if preferred is not None and preferred in self.slots and self._usable(preferred):
            return preferred
        return next((s for s in self._order() if self._usable(s)), None)

    def begin_release(self, task_id: int, now: float, preferred: int | None = None) -> int | None:
        """Fire the next usable slot for ``task_id``. Returns the slot, or None if nothing can be fired."""
        if self._active is not None or task_id in self.released_tasks:
            return None
        slot = self.next_slot(preferred)
        if slot is None:
            return None
        self.fired.add(slot)
        self.released_tasks.add(task_id)
        self._persist()  # write-ahead
        self.mechanism.release(slot)
        self._active = _Release(slot, task_id, now)
        return slot

    def poll_release(self, now: float) -> ReleaseOutcome:
        r = self._active
        if r is None:
            return ReleaseOutcome.PENDING
        if not self.sensors.has_feedback:
            if now - r.started < self.confirm_s:
                return ReleaseOutcome.PENDING
            self.mechanism.lock(r.slot)
            self._active = None
            return ReleaseOutcome.RELEASED_UNCONFIRMED
        if self.sensors.present(r.slot) is False:
            self.mechanism.lock(r.slot)
            self._active = None
            return ReleaseOutcome.RELEASED
        if now - r.started < self.confirm_s:
            return ReleaseOutcome.PENDING
        if not r.retried:
            self.mechanism.lock(r.slot)
            self.mechanism.release(r.slot)
            r.retried = True
            r.started = now
            return ReleaseOutcome.PENDING
        self.mechanism.lock(r.slot)
        self.bad.add(r.slot)
        self.released_tasks.discard(r.task_id)
        self._persist()
        self._active = None
        return ReleaseOutcome.FAILED
