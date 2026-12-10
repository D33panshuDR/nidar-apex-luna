"""Build the delivery drone's hardware seams from ``air.yaml`` ``delivery`` settings."""

from __future__ import annotations

from dataclasses import dataclass

from rs_common.config import DeliveryConfig, KitSlot

from ..fc.base import FlightController
from .drop_zone import DropZoneCheck, NoDropZoneCheck, StubDropZoneCheck
from .mechanism import ReleaseMechanism, ServoRelease, StubRelease
from .sensors import OpenLoopSensors, SlotSensors, StubSlotSensors


@dataclass(frozen=True, slots=True)
class DeliveryHardware:
    """Everything a delivery drone uses to sense and move its payload."""

    sensors: SlotSensors
    mechanism: ReleaseMechanism
    drop_zone: DropZoneCheck


def make_delivery_hardware(cfg: DeliveryConfig, kits: tuple[KitSlot, ...], fc: FlightController) -> DeliveryHardware:
    """Pick the sensor, mechanism and drop-zone check named in ``cfg``.

    Add a real driver here when you replace a stub (see docs/how-to/work-on-delivery.md).
    """
    sensors: SlotSensors = OpenLoopSensors() if cfg.kit_sensors == "none" else StubSlotSensors()
    mechanism: ReleaseMechanism = ServoRelease(kits, fc) if cfg.release == "servo" else StubRelease()
    drop_zone: DropZoneCheck = NoDropZoneCheck() if cfg.drop_zone_check == "none" else StubDropZoneCheck()
    return DeliveryHardware(sensors, mechanism, drop_zone)
