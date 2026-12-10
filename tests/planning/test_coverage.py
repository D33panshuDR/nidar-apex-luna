"""Coverage planner: geometry checked in the local frame with shapely."""
import pytest
from rs_common.geo import EN, LatLon, LocalFrame
from rs_planning.coverage import plan_coverage
from rs_planning.route import PlanningError, RouteEnd
from shapely.geometry import LineString, Point, Polygon

ORIGIN = LatLon(-35.363262, 149.165237)
FRAME = LocalFrame(ORIGIN)


def square(side_m: float) -> list[LatLon]:
    h = side_m / 2
    return [FRAME.to_latlon(EN(dx, dy)) for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]


def rect(w: float, h: float) -> list[LatLon]:
    return [FRAME.to_latlon(EN(x, y)) for x, y in ((0, 0), (w, 0), (w, h), (0, h))]


def en(route) -> list[tuple[float, float]]:
    return [(p.e, p.n) for p in (FRAME.to_en(w.pos) for w in route.waypoints)]


def test_one_drone_square_flies_evenly_spaced_lanes_inside_the_area():
    (r,) = plan_coverage(square(100), ["S1"], 20, FRAME)

    pts = en(r)
    area = Polygon([(p.e, p.n) for p in map(FRAME.to_en, square(100))]).buffer(0.01)
    assert len(pts) == 10  # 5 lanes x 2 ends
    assert all(area.contains(Point(p)) for p in pts)
    assert r.on_end is RouteEnd.RTL and r.source == "coverage"


def test_lanes_run_along_the_long_axis():
    (r,) = plan_coverage(rect(200, 60), ["S1"], 20, FRAME, start=FRAME.to_latlon(EN(0, 0)))

    first_lane = LineString(en(r)[:2])
    assert first_lane.length == pytest.approx(200, abs=0.5)


def test_route_starts_at_the_lane_end_nearest_the_start_point():
    start = FRAME.to_latlon(EN(200, 60))

    (r,) = plan_coverage(rect(200, 60), ["S1"], 20, FRAME, start=start)

    assert Point(en(r)[0]).distance(Point(200, 50)) < 0.5


def test_two_drones_split_the_area_into_equal_strips():
    a, b = plan_coverage(square(120), ["S1", "S2"], 20, FRAME)

    assert (a.vehicle, b.vehicle) == ("S1", "S2")
    assert a.length_m() == pytest.approx(b.length_m(), rel=0.05)
    assert max(n for _, n in en(a)) < min(n for _, n in en(b)) or max(n for _, n in en(b)) < min(n for _, n in en(a))


def test_margin_keeps_waypoints_away_from_the_boundary():
    (r,) = plan_coverage(square(100), ["S1"], 20, FRAME, margin_m=10)

    edge = Polygon([(p.e, p.n) for p in map(FRAME.to_en, square(100))]).exterior
    assert min(edge.distance(Point(p)) for p in en(r)) >= 10 - 0.01


def test_altitude_is_applied_to_every_waypoint():
    (r,) = plan_coverage(square(60), ["S1"], 20, FRAME, alt_rel_m=25)

    assert {w.alt_rel_m for w in r.waypoints} == {25}


@pytest.mark.parametrize("kwargs, msg", [
    ({"vehicles": []}, "no vehicles"),
    ({"vehicles": ["S1", "S1"]}, "repeated"),
    ({"spacing_m": 0}, "spacing"),
    ({"margin_m": 60}, "vanishes"),
    ({"area": square(100)[:2]}, "at least 3"),
])
def test_invalid_inputs_raise_planning_error(kwargs, msg):
    args = {"area": square(100), "vehicles": ["S1"], "spacing_m": 20, "frame": FRAME} | kwargs

    with pytest.raises(PlanningError, match=msg):
        plan_coverage(**args)


def test_self_intersecting_area_is_rejected():
    bow = [FRAME.to_latlon(EN(x, y)) for x, y in ((0, 0), (100, 100), (100, 0), (0, 100))]

    with pytest.raises(PlanningError, match="self-intersecting"):
        plan_coverage(bow, ["S1"], 20, FRAME)
