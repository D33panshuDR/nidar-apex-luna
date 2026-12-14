"""Flight Controller Interface: the only path from rs_air to the FC.

Implementations: :class:`~rs_air.fc.mavlink.MavlinkFci` (ArduCopter over MAVLink) and the test fake
``tests/air/fake_fc.py``.
Positions are local ENU metres around the mission origin; altitude is relative
to home (the drone's pad spot, which is at ground level).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Protocol

from rs_common.geo import EN, LatLon


class FcMode(str, Enum):
    STABILIZE = "STABILIZE"
    GUIDED = "GUIDED"
    AUTO = "AUTO"
    LOITER = "LOITER"
    BRAKE = "BRAKE"
    RTL = "RTL"
    LAND = "LAND"
    UNKNOWN = "UNKNOWN"


# ArduCopter custom_mode numbers (reported in STATUS.mode).
COPTER_MODE_NUM = {FcMode.STABILIZE: 0, FcMode.AUTO: 3, FcMode.GUIDED: 4, FcMode.LOITER: 5, FcMode.RTL: 6,
                   FcMode.LAND: 9, FcMode.BRAKE: 17}
COPTER_NUM_MODE = {v: k for k, v in COPTER_MODE_NUM.items()}

FAILSAFE_MODES = (FcMode.RTL, FcMode.LAND)


class GpsFix(IntEnum):
    NONE = 0
    FIX_3D = 3
    DGPS = 4
    RTK_FLOAT = 5
    RTK_FIXED = 6


@dataclass(frozen=True)
class FcState:
    connected: bool
    armed: bool
    mode: FcMode
    pos: EN
    alt_m: float
    heading_deg: float
    gs_mps: float
    vz_mps: float            # up positive
    roll_rad: float
    pitch_rad: float
    batt_pct: int
    batt_v: float
    ekf_ok: bool
    gps_fix: GpsFix
    time_ok: bool
    mission_seq: int          # current AUTO item index
    mission_count: int
    landed: bool
    failsafe: str = ""        # last FC failsafe reason ("" = none)
    vel: EN = field(default_factory=lambda: EN(0.0, 0.0))  # horizontal velocity (east, north) m/s
    boot_id: int = 0          # changes when the FC reboots


@dataclass(frozen=True)
class IntentResult:
    ok: bool
    reason: str = ""


@dataclass(frozen=True)
class MissionItem:
    pos: EN
    alt_m: float


class FlightController(Protocol):
    def state(self) -> FcState: ...

    def poll(self) -> None:
        """Process incoming FC messages (non-blocking)."""

    def arm_and_takeoff(self, alt_m: float) -> IntentResult: ...

    def upload_mission(self, items: list[MissionItem]) -> IntentResult:
        """Replace the AUTO mission (item 0 is the first waypoint)."""

    def set_mode(self, mode: FcMode) -> IntentResult: ...

    def goto(self, pos: EN, alt_m: float, speed_mps: float | None = None) -> IntentResult:
        """GUIDED position target."""

    def set_servo(self, channel: int, pwm: int) -> IntentResult: ...

    def set_origin(self, origin: LatLon) -> None:
        """Mission origin for the local ENU frame (from the mission package)."""

    def set_params(self, params: dict[str, float]) -> IntentResult:
        """Set and read back parameters (pre-flight only)."""

    def upload_fence(self, polygon: list[EN]) -> IntentResult:
        """Inclusion polygon fence (pre-flight only)."""

    def companion_heartbeat(self) -> None:
        """Agent liveness heartbeat (component 191) watched by the FC Lua watchdog."""

    def proxy_gcs_heartbeat(self) -> None:
        """GCS heartbeat (the GCS's sysid) — only while the GCS is really heard over LoRa (HeartbeatProxy)."""
