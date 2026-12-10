"""In-memory FlightController for rs_air tests: state is set by the test, intents are recorded."""
from __future__ import annotations

from dataclasses import replace

from rs_air.fc.base import FcMode, FcState, GpsFix, IntentResult, MissionItem
from rs_common.geo import EN, LatLon


def ground_state(**kw: object) -> FcState:
    base = FcState(connected=True, armed=False, mode=FcMode.STABILIZE, pos=EN(0, 0), alt_m=0.0, heading_deg=0.0,
                   gs_mps=0.0, vz_mps=0.0, roll_rad=0.0, pitch_rad=0.0, batt_pct=100, batt_v=16.0, ekf_ok=True,
                   gps_fix=GpsFix.FIX_3D, time_ok=True, mission_seq=0, mission_count=0, landed=True)
    return replace(base, **kw)


class FakeFc:
    def __init__(self, state: FcState | None = None) -> None:
        self.s = state or ground_state()
        self.calls: list[tuple] = []
        self.takeoff_ok = True
        self.polls = 0
        self.heartbeats = 0

    def set(self, **kw: object) -> None:
        self.s = replace(self.s, **kw)

    def state(self) -> FcState:
        return self.s

    def poll(self) -> None:
        self.polls += 1

    def arm_and_takeoff(self, alt_m: float) -> IntentResult:
        self.calls.append(("takeoff", alt_m))
        if self.takeoff_ok:
            self.set(armed=True, mode=FcMode.GUIDED, landed=False)
        return IntentResult(self.takeoff_ok, "" if self.takeoff_ok else "arm rejected")

    def upload_mission(self, items: list[MissionItem]) -> IntentResult:
        return IntentResult(True)

    def set_mode(self, mode: FcMode) -> IntentResult:
        self.calls.append(("mode", mode))
        self.set(mode=mode)
        return IntentResult(True)

    def goto(self, pos: EN, alt_m: float, speed_mps: float | None = None) -> IntentResult:
        self.calls.append(("goto", pos, alt_m))
        return IntentResult(True)

    def set_servo(self, channel: int, pwm: int) -> IntentResult:
        self.calls.append(("servo", channel, pwm))
        return IntentResult(True)

    def set_origin(self, origin: LatLon) -> None: ...

    def set_params(self, params: dict[str, float]) -> IntentResult:
        return IntentResult(True)

    def upload_fence(self, polygon: list[EN]) -> IntentResult:
        return IntentResult(True)

    def companion_heartbeat(self) -> None:
        self.heartbeats += 1

    def proxy_gcs_heartbeat(self) -> None: ...

    def gotos(self) -> list[tuple]:
        return [c for c in self.calls if c[0] == "goto"]

    def servos(self) -> list[tuple]:
        return [c for c in self.calls if c[0] == "servo"]
