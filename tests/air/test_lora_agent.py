"""The agent with a LoRa node: GCS heartbeat relay to the FC, the LORA health bit, and the LoRa settings."""
import pytest
from fake_fc import FakeFc
from pydantic import ValidationError
from rs_air.agent import Agent
from rs_air.delivery.hardware import make_delivery_hardware
from rs_air.fc.base import FcMode
from rs_air.geotag.tracker import FrameDetection
from rs_air.lora.frames import Beacon, Report, TargetAck, Task, TaskStatus
from rs_air.lora.node import LoraNode
from rs_air.store import StateStore
from rs_common.config import AirConfig, DeliveryConfig, Fleet, FleetVehicle, LoraAirConfig
from rs_common.geo import EN, LatLon, LocalFrame
from rs_common.protocol import DeliveryPhase, DeliveryReason, Health
from test_lora_node import KEY, FakeRadio
from test_survey_and_agent import DELIVERY, SCOUT, Clock, FakeLink, FixedSource

FRAME = LocalFrame(LatLon(-35.363262, 149.165237))


class CountingFc(FakeFc):
    def __init__(self) -> None:
        super().__init__()
        self.proxied = 0

    def proxy_gcs_heartbeat(self) -> None:
        self.proxied += 1


@pytest.fixture
def setup(tmp_path):
    clock, link, fc, radio = Clock(), FakeLink(), CountingFc(), FakeRadio()
    node = LoraNode(sysid=1, slot=0, key=KEY, radio=radio, fc=fc)
    agent = Agent(SCOUT, AirConfig(), FRAME, fc, link, StateStore(tmp_path), clock, lambda: 0.0,
                  frame_source=FixedSource([]), lora=node)
    return agent, clock, link, fc, radio


def run(agent: Agent, clock: Clock, until: float, step: float = 0.1) -> None:
    while clock.t < until:
        agent.tick()
        clock.t = round(clock.t + step, 3)


def run_with_beacons(agent: Agent, clock: Clock, radio: FakeRadio, until: float, first_seq: int = 1) -> None:
    """A beacon every second (one slot each, slot 0 opens 0.5 s after it)."""
    seq = first_seq
    while clock.t < until:
        if clock.t == int(clock.t):
            radio.push(Beacon(seq, True, 250, 500, 1))
            seq += 1
        agent.tick()
        clock.t = round(clock.t + 0.1, 3)


def test_gcs_heartbeat_is_relayed_at_1_hz_when_only_lora_hears_the_gcs(setup) -> None:
    agent, clock, _, fc, radio = setup
    radio.push(Beacon(1, True, 250, 500, 4))

    run(agent, clock, 3.0)

    assert fc.proxied == 3


def test_no_relay_while_the_gcs_is_heard_over_ip(setup) -> None:
    agent, clock, link, fc, radio = setup
    link.last_gcs_rx = 2.9
    radio.push(Beacon(1, True, 250, 500, 4))

    run(agent, clock, 3.0)

    assert fc.proxied == 0


def test_no_relay_without_lora_beacons(setup) -> None:
    agent, clock, _, fc, _ = setup

    run(agent, clock, 3.0)

    assert fc.proxied == 0


def test_relay_stops_once_beacons_go_stale(setup) -> None:
    agent, clock, _, fc, radio = setup
    radio.push(Beacon(1, True, 250, 500, 4))
    run(agent, clock, 20.0)

    assert fc.proxied == 12  # t = 0..11: the beacon is fresh for 12 s


def test_health_has_the_lora_bit_while_beacons_are_fresh(setup) -> None:
    agent, clock, _, fc, radio = setup
    radio.push(Beacon(1, True, 250, 500, 4))
    run(agent, clock, 1.0)

    assert Health.LORA in agent.health(fc.state(), clock.t)


def test_health_lacks_the_lora_bit_without_beacons(setup) -> None:
    agent, clock, _, fc, _ = setup

    assert Health.LORA not in agent.health(fc.state(), clock.t)


def fleet(*vehicles: FleetVehicle) -> Fleet:
    return Fleet(mission_origin={"lat": 0, "lon": 0}, vehicles=vehicles)  # type: ignore[arg-type]


def v(sysid: int, slot: int | None = None) -> FleetVehicle:
    return FleetVehicle(callsign=f"V{sysid}", sysid=sysid, role="scout", udp_port=14000 + sysid, band_m=10,
                        lora_slot=slot)


def test_lora_slot_defaults_to_the_index_by_sysid() -> None:
    f = fleet(v(12), v(1), v(11))

    assert [f.lora_slot(x) for x in f.vehicles] == [2, 0, 1]


def test_explicit_lora_slot_wins() -> None:
    f = fleet(v(12, slot=5), v(1))

    assert f.lora_slot(f.vehicles[0]) == 5


def test_lora_enabled_without_device_is_refused() -> None:
    with pytest.raises(ValidationError, match="lora.device"):
        LoraAirConfig(enabled=True)


@pytest.mark.parametrize("key", ["role", "Mode", "connection_type", "confirm", "ack", "Baud-Rate"])
def test_lora_module_settings_may_not_change_what_rs_air_owns(key: str) -> None:
    with pytest.raises(ValidationError, match="role, confirm or baud"):
        LoraAirConfig(module={key: "1"})


# ------------------------------------------------------------ mission frames over LoRa (ADR 0006)
def delivery_setup(tmp_path):
    clock, link, fc, radio = Clock(), FakeLink(), CountingFc(), FakeRadio()
    node = LoraNode(sysid=DELIVERY.sysid, slot=0, key=KEY, radio=radio, fc=fc)
    agent = Agent(DELIVERY, AirConfig(), FRAME, fc, link, StateStore(tmp_path), clock, lambda: 0.0,
                  hardware=make_delivery_hardware(DeliveryConfig(), DELIVERY.kits, fc), lora=node)
    return agent, clock, fc, radio


def test_lora_task_starts_the_delivery_at_the_drones_own_band(tmp_path) -> None:
    agent, _, fc, radio = delivery_setup(tmp_path)
    radio.push(Task(5, DELIVERY.sysid, False, 77, 3, 20.0, 0.0, 5.0, 0))

    agent.tick()

    assert fc.calls[0] == ("takeoff", DELIVERY.band_m)


def test_lora_task_phase_goes_back_over_lora(tmp_path) -> None:
    agent, clock, _, radio = delivery_setup(tmp_path)
    radio.push(Task(5, DELIVERY.sysid, False, 77, 3, 20.0, 0.0, 5.0, 0))
    agent.tick()

    run_with_beacons(agent, clock, radio, 4.0, first_seq=6)

    assert any(isinstance(f, TaskStatus) and f.task_id == 77 for f in radio.frames())


def test_lora_abort_aborts_the_running_task(tmp_path) -> None:
    agent, _, fc, radio = delivery_setup(tmp_path)
    radio.push(Task(5, DELIVERY.sysid, False, 77, 3, 20.0, 0.0, 5.0, 0))
    agent.tick()

    radio.push(Task(6, DELIVERY.sysid, True, 77, 3, 20.0, 0.0, 5.0, 0))
    agent.tick()

    assert agent.delivery is not None and agent.delivery.reason == DeliveryReason.OPERATOR_ABORT
    assert fc.calls[-1] == ("mode", FcMode.RTL)


def test_lora_task_to_a_survey_drone_is_rejected(setup) -> None:
    agent, _, link, _, radio = setup
    radio.push(Task(5, 1, False, 77, 3, 20.0, 0.0, 5.0, 0))

    agent.tick()

    assert [m.phase for m in link.sent if m.get_type() == "RS_DELIVERY_STATUS"] == [DeliveryPhase.REJECTED]


def test_scout_report_is_offered_to_lora_and_a_lora_ack_stops_it(tmp_path) -> None:
    clock, link, fc, radio = Clock(), FakeLink(), CountingFc(), FakeRadio()
    fc.set(armed=True, landed=False, alt_m=30.0, mode=FcMode.GUIDED)
    node = LoraNode(sysid=1, slot=0, key=KEY, radio=radio, fc=fc)
    agent = Agent(SCOUT, AirConfig(), FRAME, fc, link, StateStore(tmp_path), clock, lambda: 0.0,
                  frame_source=FixedSource([FrameDetection(EN(10, 5), 1.0, 0.95)]), lora=node)
    run_with_beacons(agent, clock, radio, 3.0)
    seq = next(f.report_seq for f in radio.frames() if isinstance(f, Report))

    radio.push(TargetAck(20, 1, seq, 4, 1, 0))
    agent.tick()

    assert agent.survey is not None and seq not in agent.survey.pending
