from __future__ import annotations

from rs_common.config import DispatchPolicy, FusionPolicy, MissionConfig
from rs_common.geo import EN, LatLon, LocalFrame
from rs_mission.dispatch import DroneState
from rs_mission.planner import MissionPlanner, PublishTarget, ReportView, TaskView
from shapely.geometry import Polygon

ORIGIN = LatLon(-35.3632, 149.1652)
FRAME = LocalFrame(ORIGIN)
BOUNDARY = Polygon([(-150, -150), (150, -150), (150, 150), (-150, 150)])
CFG = MissionConfig(fusion=FusionPolicy(), dispatch=DispatchPolicy(offset_m=2.5))


def planner() -> MissionPlanner:
    return MissionPlanner(CFG, FRAME, BOUNDARY)


def report(seq: int, e: float = 20, n: float = 30, n_obs: int = 3, conf: float = 0.8, track: int = 1,
           sysid: int = 21) -> ReportView:
    ll = FRAME.to_latlon(EN(e, n))
    return ReportView(sysid=sysid, report_seq=seq, track_id=track, lat=ll.lat, lon=ll.lon, sigma_m=0.5,
                      confidence=conf, n_obs=n_obs, multiplicity=1, observed_unix_ms=1000 * seq)


def drone(name: str = "D1", e: float = 0) -> DroneState:
    return DroneState(callsign=name, pos=EN(e, 0), connected=True, healthy=True, battery_pct=90, kits=1, busy=False)


def task(task_id: int, phase: str, final: bool, target_id: int = 1, vehicle: str = "D1", seen: tuple[str, ...] = (),
         reason: str = "") -> TaskView:
    return TaskView(task_id=task_id, target_id=target_id, vehicle=vehicle, phase=phase, reason=reason,
                    is_final=final, kits_mask=1, phases_seen=frozenset(seen))


def test_confirmed_target_is_published_but_not_dispatched_in_manual_mode() -> None:
    p = planner()

    acts = p.tick([report(1)], [], [drone()], auto=False)

    assert acts == []
    assert [t.status for t in p.publish()] == ["CONFIRMED"]


def test_weak_target_stays_candidate_with_reason() -> None:
    p = planner()

    acts = p.tick([report(1, n_obs=1, conf=0.5)], [], [drone()], auto=True)

    [t] = p.publish()
    assert acts == []
    assert t.status == "CANDIDATE" and "evidence" in t.note


def test_auto_mode_dispatches_nearest_drone_to_an_offset_drop_point() -> None:
    p = planner()

    acts = p.tick([report(1)], [], [drone("D1", 100), drone("D2", 0)], auto=True)

    [d] = acts
    assert d.vehicle == "D2" and d.target_id == 1
    drop = FRAME.to_en(LatLon(d.lat, d.lon))
    assert abs(drop.dist(EN(20, 30)) - 2.5) < 0.05
    assert d.drop_alt_m == CFG.dispatch.drop_alt_m


def test_same_report_seen_twice_is_ingested_once() -> None:
    p = planner()
    p.tick([report(1)], [], [], auto=False)

    p.tick([report(1)], [], [], auto=False)

    assert p.targets[1].n_obs == 3


def test_no_second_dispatch_while_the_first_is_in_flight() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=True)

    acts = p.tick([report(1)], [], [drone(), drone("D2")], auto=True)

    assert acts == []


def test_dispatch_result_marks_target_tasked() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=True)

    p.dispatch_result(1, "D1", 9)

    assert p.targets[1].status == "TASKED" and p.targets[1].task_id == 9


def test_refused_dispatch_is_retried_next_tick() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=True)
    p.dispatch_result(1, "D1", None, "busy")

    acts = p.tick([], [], [drone()], auto=True)

    assert len(acts) == 1


def test_released_task_marks_target_delivered() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=True)

    p.tick([], [task(4, "DONE", True, seen=("ACCEPTED", "RELEASED", "RETURNING"))], [drone()], auto=True)

    assert p.targets[1].status == "DELIVERED" and p.targets[1].task_id == 4


def test_failed_task_is_retried_on_another_drone() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=True)

    acts = p.tick([], [task(4, "DONE", True, seen=("ACCEPTED", "ABORTED"), reason="TIMEOUT")],
                  [drone("D1", 0), drone("D2", 50)], auto=True)

    [d] = acts
    assert d.vehicle == "D2"


def test_target_fails_after_three_attempts() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=False)
    tasks = [task(i, "UNANSWERED", True, vehicle=f"D{i}") for i in (1, 2, 3)]

    p.tick([], tasks, [drone("D9")], auto=True)

    assert p.targets[1].status == "FAILED"


def test_manual_dispatch_from_the_ui_is_picked_up_from_the_board() -> None:
    p = planner()
    p.tick([report(1)], [], [drone()], auto=False)

    p.publish()

    p.tick([], [task(2, "TRANSIT", False)], [drone()], auto=False)

    [t] = p.publish()
    assert t.status == "TASKED" and t.task_id == 2


def test_busy_drone_is_not_dispatched_again() -> None:
    p = planner()
    other = report(2, e=-80, n=-80, track=2)
    p.tick([report(1)], [task(5, "TRANSIT", False, target_id=0)], [drone()], auto=False)

    acts = p.tick([other], [task(5, "TRANSIT", False, target_id=0)], [drone()], auto=True)

    assert acts == []


def test_unchanged_targets_are_not_republished() -> None:
    p = planner()
    p.tick([report(1)], [], [], auto=False)
    p.publish()

    p.tick([report(1)], [], [], auto=False)

    assert p.publish() == []


def test_adopted_targets_are_not_duplicated_after_restart() -> None:
    p = planner()
    ll = FRAME.to_latlon(EN(20, 30))
    p.adopt([PublishTarget(3, ll.lat, ll.lon, 0.5, "CONFIRMED", 3, 0.8, "confirmed", 0)])

    p.tick([report(1)], [], [], auto=False)

    assert list(p.targets) == [3]
