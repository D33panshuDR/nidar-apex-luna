"""Delivery state machine driven through a fake FC and a virtual clock."""
import pytest
from fake_fc import FakeFc
from rs_air.delivery.behaviour import DeliveryBehaviour, DeliveryTask
from rs_air.delivery.mechanism import ServoRelease
from rs_air.delivery.payload import PayloadController
from rs_air.delivery.sensors import OpenLoopSensors
from rs_air.fc.base import FcMode
from rs_air.store import StateStore
from rs_common.config import DeliveryConfig, KitSlot
from rs_common.geo import EN
from rs_common.protocol import DeliveryPhase as P
from rs_common.protocol import DeliveryReason as R

DROP = EN(30.0, 0.0)
TASK = DeliveryTask(task_id=5, target_id=2, drop=DROP, drop_alt_m=5.0, cruise_alt_m=15.0, expiry_s=0, slot=None)


class Rig:
    def __init__(self, kits: int = 1, cfg: DeliveryConfig | None = None, drop_zone: object = None) -> None:
        self.fc = FakeFc()
        slots = tuple(KitSlot(slot=i, servo_channel=9 + i) for i in range(kits))
        self.payload = PayloadController(slots, ServoRelease(slots, self.fc), OpenLoopSensors(), StateStore(None), confirm_s=1.0)
        self.events: list[tuple[int, P, R]] = []
        self.b = DeliveryBehaviour(self.fc, self.payload, cfg or DeliveryConfig(settle_s=2.0, post_release_s=1.0),
                                   lambda t, p, r: self.events.append((t, p, r)), drop_zone)
        self.t = 0.0

    def step(self, dt: float = 0.1, **state: object) -> None:
        self.fc.set(**state)
        self.t += dt
        self.b.step(self.fc.state(), self.t)

    def phases(self) -> list[P]:
        return [p for _, p, _ in self.events]

    def fly_to_hover_over_drop(self) -> None:
        self.b.start(TASK, self.fc.state(), self.t)
        self.step(alt_m=15.0)
        self.step(pos=DROP, gs_mps=0.0)
        self.step(alt_m=5.0)


def test_full_delivery_runs_every_phase_in_order():
    rig = Rig()
    rig.fly_to_hover_over_drop()

    rig.step(2.1)                 # settled -> release
    rig.step(1.0)                 # open-loop confirm
    rig.step(1.0)                 # post-release wait -> climb
    rig.step(alt_m=15.0)          # back at band -> RTL
    rig.step(landed=True, armed=False)

    assert rig.phases() == [P.ACCEPTED, P.TAKEOFF, P.TRANSIT, P.DESCEND, P.RELEASING, P.RELEASED, P.CLIMBING,
                            P.RETURNING, P.DONE]
    assert rig.fc.gotos() == [("goto", DROP, 15.0), ("goto", DROP, 5.0), ("goto", DROP, 15.0)]
    assert ("mode", FcMode.RTL) in rig.fc.calls and rig.b.phase is P.IDLE


def test_release_waits_for_settle_time():
    rig = Rig()
    rig.fly_to_hover_over_drop()

    rig.step(1.0)

    assert rig.b.phase is P.DESCEND and rig.fc.servos() == []


def test_drift_during_settle_restarts_the_settle_timer():
    rig = Rig()
    rig.fly_to_hover_over_drop()
    rig.step(1.5)

    rig.step(0.1, gs_mps=2.0)
    rig.step(1.5, gs_mps=0.0)

    assert rig.b.phase is P.DESCEND


@pytest.mark.parametrize(("kits", "state", "reason"), [
    (0, {}, R.NO_KITS),
    (1, {"ekf_ok": False}, R.NOT_READY),
    (1, {"connected": False}, R.NOT_READY),
])
def test_start_is_rejected_when_not_able_to_deliver(kits, state, reason):
    rig = Rig(kits=kits)
    rig.fc.set(**state)

    rig.b.start(TASK, rig.fc.state(), 0.0)

    assert rig.events == [(5, P.REJECTED, reason)] and rig.fc.calls == []


def test_second_task_while_busy_is_rejected():
    rig = Rig(kits=2)
    rig.b.start(TASK, rig.fc.state(), 0.0)

    rig.b.start(DeliveryTask(6, 3, DROP, 5.0, 15.0, 0, None), rig.fc.state(), 0.1)

    assert rig.events[-1] == (6, P.REJECTED, R.BUSY)


def test_resent_task_repeats_current_phase_without_restarting():
    rig = Rig()
    rig.b.start(TASK, rig.fc.state(), 0.0)

    rig.b.start(TASK, rig.fc.state(), 0.5)

    assert rig.events[-1] == (5, P.TAKEOFF, R.NONE) and len(rig.fc.calls) == 1


def test_failed_takeoff_aborts_and_frees_the_drone():
    rig = Rig()
    rig.fc.takeoff_ok = False

    rig.b.start(TASK, rig.fc.state(), 0.0)

    assert rig.events[-2:] == [(5, P.ABORTED, R.ARM_FAILED), (5, P.DONE, R.ARM_FAILED)] and rig.b.task is None


def test_operator_abort_before_release_sends_drone_home():
    rig = Rig()
    rig.b.start(TASK, rig.fc.state(), 0.0)
    rig.step(alt_m=15.0)

    rig.b.abort(5, rig.t)

    assert rig.phases()[-2:] == [P.ABORTED, P.RETURNING]
    assert rig.events[-1][2] is R.OPERATOR_ABORT and rig.fc.s.mode is FcMode.RTL


def test_abort_after_release_is_ignored():
    rig = Rig()
    rig.fly_to_hover_over_drop()
    rig.step(2.1)

    rig.b.abort(5, rig.t)

    assert rig.b.phase is P.RELEASING


def test_fc_failsafe_aborts_without_taking_control():
    rig = Rig()
    rig.b.start(TASK, rig.fc.state(), 0.0)
    rig.step(alt_m=15.0)
    calls = len(rig.fc.calls)

    rig.step(mode=FcMode.RTL)

    assert rig.events[-2] == (5, P.ABORTED, R.FC_FAILSAFE) and len(rig.fc.calls) == calls


def test_operator_hold_pauses_without_abort():
    rig = Rig()
    rig.b.start(TASK, rig.fc.state(), 0.0)
    rig.step(alt_m=15.0)

    rig.step(mode=FcMode.LOITER, pos=DROP)

    assert rig.b.phase is P.TRANSIT


def test_step_timeout_aborts():
    rig = Rig(cfg=DeliveryConfig(step_timeout_s=10.0))
    rig.b.start(TASK, rig.fc.state(), 0.0)
    rig.step(alt_m=15.0)

    rig.step(10.5)

    assert R.TIMEOUT in [r for _, _, r in rig.events]


def test_expired_task_aborts():
    rig = Rig()
    rig.b.start(DeliveryTask(5, 2, DROP, 5.0, 15.0, expiry_s=30, slot=None), rig.fc.state(), 0.0)
    rig.step(alt_m=15.0)

    rig.step(31.0)

    assert (5, P.ABORTED, R.EXPIRED) in rig.events


def test_airborne_start_skips_takeoff():
    rig = Rig()
    rig.fc.set(armed=True, landed=False, alt_m=12.0, mode=FcMode.GUIDED)

    rig.b.start(TASK, rig.fc.state(), 0.0)

    assert rig.phases() == [P.ACCEPTED, P.TRANSIT] and ("takeoff", 15.0) not in rig.fc.calls


class DropZone:
    """DropZoneCheck fake: a fixed answer."""

    def __init__(self, clear: bool | None, ok: bool = True) -> None:
        self.answer = clear
        self.ok = ok

    def clear(self, fcs, drop) -> bool | None:
        return self.answer


@pytest.mark.parametrize("answer", [False, None])
def test_release_is_held_while_the_drop_zone_is_not_clear(answer):
    rig = Rig(drop_zone=DropZone(answer))
    rig.fly_to_hover_over_drop()

    rig.step(5.0)

    assert rig.b.phase is P.DESCEND and rig.fc.servos() == []


def test_release_goes_ahead_once_the_drop_zone_clears():
    zone = DropZone(False)
    rig = Rig(drop_zone=zone)
    rig.fly_to_hover_over_drop()
    rig.step(5.0)
    zone.answer = True

    rig.step(0.1)

    assert rig.b.phase is P.RELEASING and rig.fc.servos() == [("servo", 9, 1900)]


def test_drop_zone_that_never_clears_ends_in_a_step_timeout():
    rig = Rig(cfg=DeliveryConfig(step_timeout_s=10.0, settle_s=2.0), drop_zone=DropZone(False))
    rig.fly_to_hover_over_drop()

    rig.step(10.5)

    assert R.TIMEOUT in [r for _, _, r in rig.events] and rig.fc.servos() == []


def test_start_is_rejected_when_the_drop_zone_check_is_down():
    rig = Rig(drop_zone=DropZone(True, ok=False))

    rig.b.start(TASK, rig.fc.state(), 0.0)

    assert rig.events == [(5, P.REJECTED, R.NOT_READY)] and rig.fc.calls == []
