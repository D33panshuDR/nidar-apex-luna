from __future__ import annotations

from rs_common.geo import EN
from rs_mission.dispatch import DroneState, choose_drop_point, drop_offset, pick_drone
from shapely.geometry import Point, Polygon

SAFE = Polygon([(0, 0), (300, 0), (300, 300), (0, 300)]).buffer(-3)


def drone(name: str, e: float, **kw: object) -> DroneState:
    base: dict[str, object] = {"connected": True, "healthy": True, "battery_pct": 90.0, "kits": 1, "busy": False}
    base.update(kw)
    return DroneState(callsign=name, pos=EN(e, 0), **base)  # type: ignore[arg-type]


def test_drop_point_is_offset_towards_the_approach_and_away_from_people() -> None:
    p = choose_drop_point(EN(100, 100), [EN(102, 100)], SAFE, 2.5, EN(80, 100))

    assert p is not None
    assert abs(p.dist(EN(100, 100)) - 2.5) < 1e-6
    assert p.dist(EN(102, 100)) >= 2.5
    assert p.e < 100


def test_drop_point_near_corner_stays_inside() -> None:
    p = choose_drop_point(EN(4, 4), [], SAFE, 2.5, None)

    assert p is not None and SAFE.contains(Point(p.e, p.n))


def test_drop_point_outside_safe_area_is_none() -> None:
    assert choose_drop_point(EN(-50, -50), [], SAFE, 2.5, None) is None


def test_offset_grows_with_uncertainty() -> None:
    assert drop_offset(2.5, 0.3) == 2.5
    assert drop_offset(2.5, 1.5) == 3.5


def test_pick_drone_prefers_nearest_eligible() -> None:
    ds = [drone("D1", 100), drone("D2", 10), drone("D3", 5, busy=True), drone("D4", 6, battery_pct=20.0),
          drone("D5", 7, kits=0), drone("D6", 8, healthy=False), drone("D7", 9, connected=False)]

    d = pick_drone(ds, EN(0, 0), min_battery_pct=40)

    assert d is not None and d.callsign == "D2"


def test_pick_drone_skips_excluded_and_returns_none_when_nobody_is_left() -> None:
    assert pick_drone([drone("D1", 1)], EN(0, 0), 40, frozenset({"D1"})) is None
