"""Survey reporting and the agent's GCS message handling, with fake FC, link and detector."""
from fake_fc import FakeFc
from rs_air.agent import Agent
from rs_air.delivery.hardware import make_delivery_hardware
from rs_air.fc.base import FcMode
from rs_air.geotag.survey import SurveyBehaviour
from rs_air.geotag.tracker import FrameDetection
from rs_air.store import StateStore
from rs_common.config import AirConfig, DeliveryConfig, FleetVehicle, KitSlot
from rs_common.geo import EN, LatLon, LocalFrame
from rs_common.protocol import DeliveryPhase, Health, deg_to_e7, new_mavlink

ORIGIN = LatLon(-35.363262, 149.165237)
FRAME = LocalFrame(ORIGIN)
SCOUT = FleetVehicle(callsign="S1", sysid=1, role="scout", udp_port=14551, band_m=30)
DELIVERY = FleetVehicle(callsign="D1", sysid=11, role="delivery", udp_port=14561, band_m=14,
                        kits=(KitSlot(slot=0, servo_channel=9),))


class Clock:
    def __init__(self) -> None:
        self.t = 0.0

    def __call__(self) -> float:
        return self.t


class FakeLink:
    def __init__(self) -> None:
        self.sent: list = []
        self.handlers: list = []
        self.last_gcs_rx = float("-inf")

    def send(self, msg) -> None:
        self.sent.append(msg)

    def on_gcs_message(self, handler) -> None:
        self.handlers.append(handler)

    def deliver(self, msg) -> None:
        """Encode/decode like the wire would, then hand to the agent."""
        gcs = new_mavlink(255, 190)
        decoded = new_mavlink(1).parse_buffer(msg.pack(gcs))[0]
        for h in self.handlers:
            h(decoded)

    def types(self) -> list[str]:
        return [m.get_type() for m in self.sent]


class FixedSource:
    """FrameSource fake: the same detections every frame."""

    def __init__(self, dets: list[FrameDetection], ok: bool = True) -> None:
        self.dets = dets
        self.ok = ok

    def __call__(self, pose) -> list[FrameDetection]:
        return list(self.dets)


def airborne_fc(alt: float = 30.0) -> FakeFc:
    fc = FakeFc()
    fc.set(armed=True, landed=False, alt_m=alt, mode=FcMode.GUIDED)
    return fc


def test_survey_reports_a_track_once_it_has_two_hits():
    reports = []
    s = SurveyBehaviour(AirConfig(), FRAME, FixedSource([FrameDetection(EN(10, 5), 1.0, 0.6)]), reports.append,
                        unix_time=lambda: 1.7e9)
    fc = airborne_fc()

    s.step(fc.state(), 0.0)
    s.step(fc.state(), 0.6)

    assert len(reports) == 1 and reports[0].n_obs == 2
    assert FRAME.to_en(reports[0].pos).dist(EN(10, 5)) < 0.01


def test_survey_does_not_detect_below_min_altitude():
    reports = []
    s = SurveyBehaviour(AirConfig(), FRAME, FixedSource([FrameDetection(EN(1, 1), 1.0, 0.95)]), reports.append,
                        unix_time=lambda: 0.0)

    s.step(airborne_fc(alt=2.0).state(), 0.0)

    assert s.frames == 0 and reports == []


def test_unacknowledged_report_is_resent_and_ack_stops_it():
    reports = []
    s = SurveyBehaviour(AirConfig(), FRAME, FixedSource([FrameDetection(EN(0, 0), 1.0, 0.95)]), reports.append,
                        unix_time=lambda: 0.0)
    fc = airborne_fc()
    s.step(fc.state(), 0.0)
    s.source = FixedSource([])

    s.step(fc.state(), 2.5)
    s.on_ack(reports[0].report_seq, target_id=4, state=1)
    s.step(fc.state(), 5.0)

    assert len(reports) == 2 and reports[0] == reports[1] and s.pending == {}


def test_agent_sends_module_status_with_health_bits():
    fc, link, clock = FakeFc(), FakeLink(), Clock()
    agent = Agent(SCOUT, AirConfig(), FRAME, fc, link, StateStore(None), clock, lambda: 0.0,
                  frame_source=FixedSource([]))

    agent.tick()

    status = next(m for m in link.sent if m.get_type() == "RS_MODULE_STATUS")
    assert status.role == 1 and Health(status.health) == Health.FC_LINK | Health.DETECTOR
    assert fc.heartbeats == 1


def test_agent_starts_delivery_task_addressed_to_it_and_reports_status():
    fc, link, clock = FakeFc(), FakeLink(), Clock()
    Agent(DELIVERY, AirConfig(), FRAME, fc, link, StateStore(None), clock, lambda: 0.0, 
          hardware=make_delivery_hardware(DeliveryConfig(), DELIVERY.kits, fc))
    drop = FRAME.to_latlon(EN(20, 0))
    gcs = new_mavlink(255, 190)

    link.deliver(gcs.rs_delivery_task_encode(77, deg_to_e7(drop.lat), deg_to_e7(drop.lon), 3, 50, 140, 0, 11, 255, 0))

    phases = [DeliveryPhase(m.phase) for m in link.sent if m.get_type() == "RS_DELIVERY_STATUS"]
    assert phases == [DeliveryPhase.ACCEPTED, DeliveryPhase.TAKEOFF]
    assert fc.calls[0] == ("takeoff", 14.0)


def test_agent_ignores_task_for_another_drone():
    fc, link, clock = FakeFc(), FakeLink(), Clock()
    Agent(DELIVERY, AirConfig(), FRAME, fc, link, StateStore(None), clock, lambda: 0.0, 
          hardware=make_delivery_hardware(DeliveryConfig(), DELIVERY.kits, fc))

    link.deliver(new_mavlink(255, 190).rs_delivery_task_encode(77, 0, 0, 3, 50, 140, 0, 12, 255, 0))

    assert link.sent == [] and fc.calls == []


def test_survey_drone_rejects_delivery_task():
    link = FakeLink()
    Agent(SCOUT, AirConfig(), FRAME, FakeFc(), link, StateStore(None), Clock(), lambda: 0.0)

    link.deliver(new_mavlink(255, 190).rs_delivery_task_encode(9, 0, 0, 3, 50, 140, 0, 1, 255, 0))

    assert [(m.get_type(), m.phase) for m in link.sent] == [("RS_DELIVERY_STATUS", DeliveryPhase.REJECTED)]


def test_agent_reports_no_detector_bit_when_the_frame_source_is_unhealthy():
    fc, link, clock = FakeFc(), FakeLink(), Clock()
    agent = Agent(SCOUT, AirConfig(), FRAME, fc, link, StateStore(None), clock, lambda: 0.0,
                  frame_source=FixedSource([], ok=False))

    agent.tick()

    status = next(m for m in link.sent if m.get_type() == "RS_MODULE_STATUS")
    assert Health(status.health) == Health.FC_LINK
