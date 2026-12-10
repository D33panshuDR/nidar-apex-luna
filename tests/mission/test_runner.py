"""Runner against a fake core that speaks the real protobuf messages."""

from __future__ import annotations

from rs.v1 import fleet_pb2, targets_pb2
from rs_common.config import MissionConfig
from rs_common.geo import EN, LatLon, LocalFrame
from rs_mission.planner import MissionPlanner
from rs_mission.runner import DispatchRefused, Runner
from shapely.geometry import Polygon

FRAME = LocalFrame(LatLon(-35.3632, 149.1652))
BOUNDARY = Polygon([(-150, -150), (150, -150), (150, 150), (-150, 150)])


class FakeCore:
    def __init__(self, refuse: str = "") -> None:
        self.b = targets_pb2.Board(auto_dispatch=True)
        self.upserts: list[targets_pb2.Target] = []
        self.dispatched: list[tuple[str, int]] = []
        self.refuse = refuse
        ll = FRAME.to_latlon(EN(20, 30))
        self.b.reports.add(sysid=21, report_seq=1, track_id=1, lat_deg=ll.lat, lon_deg=ll.lon, sigma_m=0.5,
                           confidence=0.9, n_obs=3, multiplicity=1)

    def board(self) -> targets_pb2.Board:
        return self.b

    def vehicles(self) -> list[fleet_pb2.VehicleInfo]:
        return [fleet_pb2.VehicleInfo(callsign="D1", sysid=11, role="delivery", kit_slots=1),
                fleet_pb2.VehicleInfo(callsign="S1", sysid=21, role="scout")]

    def telemetry(self) -> dict[str, fleet_pb2.Telemetry]:
        ll = FRAME.to_latlon(EN(0, 0))
        return {"D1": fleet_pb2.Telemetry(callsign="D1", connected=True, lat_deg=ll.lat, lon_deg=ll.lon,
                                          battery_pct=95, health="OK"),
                "S1": fleet_pb2.Telemetry(callsign="S1", connected=True, battery_pct=95, health="OK")}

    def upsert_target(self, t: targets_pb2.Target) -> object:
        self.upserts.append(t)
        return None

    def dispatch(self, v: str, lat: float, lon: float, target_id: int = 0, drop_alt_m: float = 0,
                 expiry_s: int = 0) -> int:
        if self.refuse:
            raise DispatchRefused(self.refuse)
        self.dispatched.append((v, target_id))
        return 42


def runner(core: FakeCore) -> Runner:
    r = Runner(core, MissionPlanner(MissionConfig(), FRAME, BOUNDARY))
    r.start()
    return r


def test_report_on_board_is_confirmed_dispatched_and_published_as_tasked() -> None:
    core = FakeCore()

    runner(core).step()

    assert core.dispatched == [("D1", 1)]
    assert [(t.id, t.status, t.task_id) for t in core.upserts] == [(1, "TASKED", 42)]


def test_refused_dispatch_leaves_target_confirmed_with_reason() -> None:
    core = FakeCore(refuse="VEHICLE_UNAVAILABLE")

    runner(core).step()

    assert core.upserts[0].status == "CONFIRMED"
    assert "VEHICLE_UNAVAILABLE" in core.upserts[0].note
