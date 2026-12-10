"""Delivery hardware seams: servo mechanism, stubs fail closed, the config factory, health bit."""
import pytest
from fake_fc import FakeFc
from rs_air.agent import Agent
from rs_air.delivery.drop_zone import NoDropZoneCheck, StubDropZoneCheck
from rs_air.delivery.hardware import DeliveryHardware, make_delivery_hardware
from rs_air.delivery.mechanism import ServoRelease, StubRelease
from rs_air.delivery.payload import PayloadController
from rs_air.delivery.sensors import OpenLoopSensors, StubSlotSensors
from rs_air.store import StateStore
from rs_common.config import AirConfig, DeliveryConfig, KitSlot
from rs_common.protocol import Health
from test_survey_and_agent import DELIVERY, FRAME, Clock, FakeLink

SLOTS = (KitSlot(slot=0, servo_channel=9, release_pwm=1950, locked_pwm=1050),)


def test_servo_release_drives_the_slot_channel_to_release_then_lock():
    fc = FakeFc()
    m = ServoRelease(SLOTS, fc)

    m.release(0)
    m.lock(0)

    assert fc.servos() == [("servo", 9, 1950), ("servo", 9, 1050)]


def test_stub_sensors_leave_no_usable_kit():
    p = PayloadController(SLOTS, ServoRelease(SLOTS, FakeFc()), StubSlotSensors(), StateStore(None))

    assert (p.kits, p.begin_release(1, now=0.0)) == (0, None)


def test_stub_release_leaves_no_usable_kit_and_never_fires():
    p = PayloadController(SLOTS, StubRelease(), OpenLoopSensors(), StateStore(None))

    assert (p.kits, p.begin_release(1, now=0.0)) == (0, None)


def test_stub_drop_zone_check_is_down_and_never_clear():
    z = StubDropZoneCheck()

    assert (z.ok, z.clear(FakeFc().state(), FRAME.to_en(FRAME.origin))) == (False, None)


def test_default_config_builds_the_hardware_that_flies_today():
    hw = make_delivery_hardware(DeliveryConfig(), SLOTS, FakeFc())

    assert isinstance(hw.sensors, OpenLoopSensors)
    assert isinstance(hw.mechanism, ServoRelease) and isinstance(hw.drop_zone, NoDropZoneCheck)


def test_stub_config_builds_the_stubs():
    cfg = DeliveryConfig(kit_sensors="stub", release="stub", drop_zone_check="stub")

    hw = make_delivery_hardware(cfg, SLOTS, FakeFc())

    assert isinstance(hw.sensors, StubSlotSensors)
    assert isinstance(hw.mechanism, StubRelease) and isinstance(hw.drop_zone, StubDropZoneCheck)


@pytest.mark.parametrize(("hardware", "payload_bit"), [
    (lambda fc: make_delivery_hardware(DeliveryConfig(), DELIVERY.kits, fc), True),
    (lambda fc: DeliveryHardware(OpenLoopSensors(), ServoRelease(DELIVERY.kits, fc), StubDropZoneCheck()), False),
    (lambda fc: DeliveryHardware(OpenLoopSensors(), StubRelease(), NoDropZoneCheck()), False),
])
def test_payload_health_bit_needs_a_kit_and_a_working_drop_zone_check(hardware, payload_bit):
    fc, link = FakeFc(), FakeLink()
    agent = Agent(DELIVERY, AirConfig(), FRAME, fc, link, StateStore(None), Clock(), lambda: 0.0,
                  hardware=hardware(fc))

    agent.tick()

    status = next(m for m in link.sent if m.get_type() == "RS_MODULE_STATUS")
    assert (Health.PAYLOAD in Health(status.health)) is payload_bit
