"""Route value objects and the all-or-nothing sender (fake core)."""
import pytest
from rs_common.geo import LatLon
from rs_planning.route import PlanningError, Route, RouteEnd, Waypoint
from rs_planning.send import send_routes, to_proto

A = Waypoint(LatLon(-35.3630, 149.1650))
B = Waypoint(LatLon(-35.3635, 149.1655), alt_rel_m=25, hold_s=3)


class Refused(Exception):
    pass


class FakeCore:
    def __init__(self, refuse: set[str] = frozenset()):
        self.refuse = refuse
        self.started: list[tuple[str, int, str, str]] = []
        self.cancelled: list[int] = []

    def follow_route(self, v, waypoints, on_end="hold", acceptance_m=0, leg_timeout_s=0, source=""):
        if v in self.refuse:
            raise Refused(v)
        self.started.append((v, len(list(waypoints)), on_end, source))
        return len(self.started)

    def cancel_route(self, route_id):
        self.cancelled.append(route_id)


def test_route_length_sums_the_legs():
    r = Route("S1", (A, B))

    assert r.length_m() == pytest.approx(71.5, abs=1.0)


@pytest.mark.parametrize("make", [
    lambda: Route("S1", ()),
    lambda: Route("", (A,)),
    lambda: Waypoint(LatLon(0, 0), alt_rel_m=-1),
    lambda: Waypoint(LatLon(0, 0), hold_s=601),
])
def test_invalid_routes_and_waypoints_raise(make):
    with pytest.raises(PlanningError):
        make()


def test_to_proto_keeps_order_and_fields():
    w = to_proto(Route("S1", (A, B)))

    assert [(x.lat_deg, x.alt_rel_m, x.hold_s) for x in w] == [(-35.3630, 0, 0), (-35.3635, 25, 3)]


def test_send_starts_every_route_and_returns_ids():
    core = FakeCore()

    ids = send_routes(core, [Route("S1", (A, B), RouteEnd.RTL, "coverage"), Route("S2", (B,))])

    assert ids == {"S1": 1, "S2": 2}
    assert core.started == [("S1", 2, "rtl", "coverage"), ("S2", 1, "hold", "")]


def test_send_cancels_started_routes_when_one_is_refused():
    core = FakeCore(refuse={"S2"})

    with pytest.raises(Refused):
        send_routes(core, [Route("S1", (A,)), Route("S2", (B,))])

    assert core.cancelled == [1]
