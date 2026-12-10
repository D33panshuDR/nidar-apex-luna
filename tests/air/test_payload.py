"""Payload controller: write-ahead, one fire per task, slot order, feedback and open-loop confirmation."""
from fake_fc import FakeFc
from rs_air.delivery.mechanism import ServoRelease
from rs_air.delivery.payload import PayloadController, ReleaseOutcome
from rs_air.delivery.sensors import OpenLoopSensors
from rs_air.store import StateStore
from rs_common.config import KitSlot

SLOTS = (KitSlot(slot=0, servo_channel=9), KitSlot(slot=1, servo_channel=10))


class Sensors:
    has_feedback = True

    def __init__(self) -> None:
        self.state: dict[int, bool | None] = {0: True, 1: True}

    def present(self, slot: int) -> bool | None:
        return self.state[slot]


def test_open_loop_release_reports_unconfirmed_after_confirm_time():
    fc = FakeFc()
    p = PayloadController(SLOTS, ServoRelease(SLOTS, fc), OpenLoopSensors(), StateStore(None), confirm_s=1.0)

    slot = p.begin_release(7, now=0.0)
    early = p.poll_release(0.5)
    late = p.poll_release(1.0)

    assert (slot, early, late) == (0, ReleaseOutcome.PENDING, ReleaseOutcome.RELEASED_UNCONFIRMED)
    assert fc.servos() == [("servo", 9, 1900), ("servo", 9, 1100)]


def test_same_task_is_never_fired_twice():
    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), OpenLoopSensors(), StateStore(None))
    p.begin_release(7, now=0.0)
    p.poll_release(5.0)

    again = p.begin_release(7, now=6.0)

    assert again is None and p.kits == 1


def test_fired_slots_survive_restart(tmp_path):
    store = StateStore(tmp_path)
    PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), OpenLoopSensors(), store).begin_release(7, now=0.0)

    reborn = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), OpenLoopSensors(), StateStore(tmp_path))

    assert reborn.kits_mask == 0b10


def test_corrupt_store_assumes_every_slot_fired(tmp_path):
    (tmp_path / "payload.json").write_text("{not json")

    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), OpenLoopSensors(), StateStore(tmp_path))

    assert p.kits == 0


def test_unreadable_sensor_makes_slot_unusable():
    s = Sensors()
    s.state[0] = None

    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), s, StateStore(None))

    assert (p.kits_mask, p.next_slot()) == (0b10, 1)


def test_sensor_confirms_release():
    s = Sensors()
    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), s, StateStore(None), confirm_s=1.0)
    p.begin_release(3, now=0.0)
    s.state[0] = False

    out = p.poll_release(0.2)

    assert out is ReleaseOutcome.RELEASED


def test_stuck_slot_retries_once_then_fails_and_is_marked_bad():
    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), Sensors(), StateStore(None), confirm_s=1.0)
    p.begin_release(3, now=0.0)

    first = p.poll_release(1.0)
    second = p.poll_release(2.0)

    assert (first, second) == (ReleaseOutcome.PENDING, ReleaseOutcome.FAILED)
    assert 0 in p.bad and p.begin_release(3, now=3.0) == 1
