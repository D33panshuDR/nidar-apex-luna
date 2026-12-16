"""ArduCopter FCI over MAVLink 2 (pymavlink), ported from rescueswarm v1.

Connects to a mavlink-router UDP endpoint (``udpin:127.0.0.1:14560``), a
serial port, or a SITL TCP port. ``poll()`` drains messages without blocking
and keeps a cached :class:`FcState`. Intents that need a handshake (arming,
takeoff, mission upload, mode change) wait up to a short timeout while still
processing messages; position targets and servo commands are fire-and-forget.

The connection speaks the rescueswarm dialect (ardupilotmega + RS_*), so with
mavlink-router the same connection also carries GCS -> companion RS_* messages.
Every received message is handed to the registered ``observers`` and every
``poll()`` runs the registered ``pumps``; the GCS bridge uses both so that it
keeps forwarding even while an intent waits for an ACK.
"""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Callable
from functools import partial

from pymavlink import mavutil
from rs_common.dialect import rescueswarm as mav
from rs_common.geo import EN, LatLon, LocalFrame
from rs_common.protocol import GCS_SYSID

from .base import COPTER_MODE_NUM, COPTER_NUM_MODE, FcMode, FcState, GpsFix, IntentResult, MissionItem

log = logging.getLogger(__name__)

COMPANION_COMP = mav.MAV_COMP_ID_ONBOARD_COMPUTER  # 191, watched by companion_watchdog.lua
GCS_COMP = mav.MAV_COMP_ID_MISSIONPLANNER
POSITION_ONLY_MASK = 0b0000_1111_1111_1000
EKF_REQUIRED = (mav.EKF_ATTITUDE | mav.EKF_VELOCITY_HORIZ | mav.EKF_POS_HORIZ_ABS)
# Messages the FCI needs, requested per link with SET_MESSAGE_INTERVAL (Hz). The FC does not stream
# anything but HEARTBEAT on a link until asked, and SRx_* rates on the companion port are not relied on.
STREAMS_HZ = {
    mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 10.0,
    mav.MAVLINK_MSG_ID_ATTITUDE: 10.0,
    mav.MAVLINK_MSG_ID_SYS_STATUS: 2.0,
    mav.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 2.0,
    mav.MAVLINK_MSG_ID_GPS_RAW_INT: 2.0,
    mav.MAVLINK_MSG_ID_MISSION_CURRENT: 2.0,
    mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2.0,
    mav.MAVLINK_MSG_ID_SYSTEM_TIME: 1.0,
}
STREAM_RETRY_S = 5.0
FAILSAFE_WORDS = ("failsafe", "fence", "battery", "ekf", "crash", "companion lost")
# Parameters are generated with ArduCopter 4.5/4.6 names and units (common/fc_params.py). ArduPilot 4.7
# renamed some of them and moved cm → m; the FCI resolves each name against the connected FC.
PARAM_RENAMES: dict[str, tuple[str, float]] = {
    "SYSID_THISMAV": ("MAV_SYSID", 1.0),
    "SYSID_MYGCS": ("MAV_GCS_SYSID", 1.0),
    "WPNAV_SPEED": ("WP_SPD", 0.01),
    "RTL_ALT": ("RTL_ALT_M", 0.01),
    "RTL_ALT_FINAL": ("RTL_ALT_FINAL_M", 0.01),
    "RTL_SPEED": ("RTL_SPEED_MS", 0.01),
    "LAND_SPEED": ("LAND_SPD_MS", 0.01),
}


class MavlinkFci:
    def __init__(self, url: str, target_sysid: int, origin: LatLon, companion_sysid: int | None = None,
                 clock: Callable[[], float] = time.monotonic, ack_timeout_s: float = 1.5,
                 gcs_sysid: int = GCS_SYSID, baud: int = 115200) -> None:
        self.target = target_sysid
        self.gcs_sysid = gcs_sysid
        self.frame = LocalFrame(origin)
        self.clock = clock
        self.ack_timeout = ack_timeout_s
        src = companion_sysid or target_sysid
        self.conn = mavutil.mavlink_connection(url, baud=baud, source_system=src, source_component=COMPANION_COMP,
                                               dialect="ardupilotmega")
        # Swap in the rescueswarm dialect (a superset) so RS_* messages decode on this connection too.
        self.conn.mav = mav.MAVLink(self.conn, srcSystem=src, srcComponent=COMPANION_COMP)
        self.conn.mav.robust_parsing = True
        self.observers: list[Callable[[mav.MAVLink_message], None]] = []
        self.pumps: list[Callable[[], None]] = []
        self._last_hb = -1e9
        self._armed = False
        self._mode = FcMode.UNKNOWN
        self._pos = EN(0.0, 0.0)
        self._alt = 0.0
        self._vel = EN(0.0, 0.0)
        self._vz = 0.0
        self._hdg = 0.0
        self._roll = self._pitch = 0.0
        self._batt_pct = 0
        self._batt_v = 0.0
        self._ekf_ok = False
        self._fix = GpsFix.NONE
        self._time_ok = False
        self._seq = 0
        self._count = 0
        self._landed = True
        self._failsafe = ""
        self._boot_ms = -1
        self._boot_id = 0
        self.gps_offset_s: float | None = None  # GPS UNIX time − local monotonic
        self._acks: dict[int, int] = {}
        self._mission_req: int | None = None
        self._mission_ack: int | None = None
        self._param_values: dict[str, float] = {}
        self._renamed_params: bool | None = None  # FC uses the ArduPilot 4.7 names (probed once)
        self._last_pos_rx = -1e9
        self._last_stream_req = -1e9

    def set_origin(self, origin: LatLon) -> None:
        self.frame = LocalFrame(origin)

    # ---------------------------------------------------------------- receive
    def poll(self) -> None:
        for pump in self.pumps:
            pump()
        while True:
            m = self.conn.recv_match(blocking=False)
            if m is None:
                break
            if m.get_type() == "BAD_DATA":
                continue
            for obs in self.observers:
                obs(m)
            self._handle(m)
        now = self.clock()
        if now - self._last_hb < 3.0 and now - self._last_pos_rx > 2.0 and now - self._last_stream_req > STREAM_RETRY_S:
            self.request_streams()  # first contact, FC reboot or a link that lost its stream settings

    def request_streams(self) -> None:
        self._last_stream_req = self.clock()
        for msg_id, hz in STREAMS_HZ.items():
            self.conn.mav.command_long_send(self.target, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                            msg_id, 1e6 / hz, 0, 0, 0, 0, 0)

    def _handle(self, m) -> None:
        if m.get_srcSystem() != self.target:
            return
        t = m.get_type()
        if t == "HEARTBEAT" and m.get_srcComponent() == mav.MAV_COMP_ID_AUTOPILOT1:
            self._last_hb = self.clock()
            self._armed = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
            self._mode = COPTER_NUM_MODE.get(m.custom_mode, FcMode.UNKNOWN)
        elif t == "GLOBAL_POSITION_INT":
            self._last_pos_rx = self.clock()
            if m.lat == 0 and m.lon == 0:
                return  # no position estimate yet (before GPS lock ArduPilot sends 0,0): keep the last one
            self._pos = self.frame.to_en(LatLon(m.lat / 1e7, m.lon / 1e7))
            self._alt = m.relative_alt / 1000.0
            self._vel = EN(m.vy / 100.0, m.vx / 100.0)  # NED → (east, north)
            self._vz = -m.vz / 100.0
            if m.hdg != 65535:
                self._hdg = m.hdg / 100.0
        elif t == "ATTITUDE":
            self._roll, self._pitch = m.roll, m.pitch
        elif t == "SYS_STATUS":
            self._batt_pct = max(0, m.battery_remaining)
            self._batt_v = m.voltage_battery / 1000.0
        elif t == "EKF_STATUS_REPORT":
            self._ekf_ok = (m.flags & EKF_REQUIRED) == EKF_REQUIRED and not (m.flags & mav.EKF_UNINITIALIZED)
        elif t == "GPS_RAW_INT":
            self._fix = GpsFix(m.fix_type) if m.fix_type in GpsFix._value2member_map_ else GpsFix.FIX_3D \
                if m.fix_type >= 3 else GpsFix.NONE
        # Wire numbering: item 0 is the dummy home, so uploaded item k is wire seq k + 1.
        # FcState.mission_seq is the 0-based index into the uploaded items (== count once complete).
        elif t == "MISSION_CURRENT":
            if self._seq < self._count:  # never move back from "complete"
                self._seq = max(0, min(self._count - 1, m.seq - 1))
        elif t == "MISSION_ITEM_REACHED":
            if self._count and m.seq >= self._count:
                self._seq = self._count  # last item reached → report complete
        elif t == "EXTENDED_SYS_STATE":
            self._landed = m.landed_state in (mav.MAV_LANDED_STATE_ON_GROUND, mav.MAV_LANDED_STATE_UNDEFINED)
        elif t == "SYSTEM_TIME":
            if self._boot_ms >= 0 and m.time_boot_ms + 5000 < self._boot_ms:
                self._boot_id += 1  # FC rebooted
            self._boot_ms = m.time_boot_ms
            if m.time_unix_usec > 1_600_000_000_000_000:
                self.gps_offset_s = m.time_unix_usec / 1e6 - self.clock()
                self._time_ok = True
        elif t == "STATUSTEXT":
            # Only warnings and worse: ArduPilot also reports "EKF3 IMU1 is using GPS", "Fence Indexed OK"…
            text = m.text.lower()
            if m.severity <= mav.MAV_SEVERITY_WARNING and any(k in text for k in FAILSAFE_WORDS) \
                    and not text.startswith("prearm"):
                self._failsafe = m.text
        elif t == "COMMAND_ACK":
            self._acks[m.command] = m.result
        elif t in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
            self._mission_req = m.seq
        elif t == "MISSION_ACK":
            self._mission_ack = m.type
        elif t == "PARAM_VALUE":
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode(errors="ignore")
            self._param_values[name.rstrip("\x00")] = m.param_value

    def state(self) -> FcState:
        connected = self.clock() - self._last_hb < 3.0
        gs = self._vel.norm()
        return FcState(connected=connected, armed=self._armed, mode=self._mode, pos=self._pos, alt_m=self._alt,
                       heading_deg=self._hdg, gs_mps=gs, vz_mps=self._vz, roll_rad=self._roll,
                       pitch_rad=self._pitch, batt_pct=self._batt_pct, batt_v=self._batt_v, ekf_ok=self._ekf_ok,
                       gps_fix=self._fix, time_ok=self._time_ok, mission_seq=self._seq,
                       mission_count=self._count, landed=self._landed, failsafe=self._failsafe,
                       vel=self._vel, boot_id=self._boot_id)

    # ---------------------------------------------------------------- helpers
    def _wait(self, pred: Callable[[], bool], timeout: float) -> bool:
        end = self.clock() + timeout
        while self.clock() < end:
            self.poll()
            if pred():
                return True
            time.sleep(0.01)
        return False

    def _command(self, cmd: int, *params: float, wait: bool = True) -> IntentResult:
        p = list(params) + [0.0] * (7 - len(params))
        self._acks.pop(cmd, None)
        self.conn.mav.command_long_send(self.target, 1, cmd, 0, *p)
        if not wait:
            return IntentResult(True, "sent")
        if not self._wait(lambda: cmd in self._acks, self.ack_timeout):
            return IntentResult(False, "no COMMAND_ACK")
        res = self._acks[cmd]
        return IntentResult(res == mav.MAV_RESULT_ACCEPTED, f"result {res}")

    # ---------------------------------------------------------------- intents
    def set_mode(self, mode: FcMode) -> IntentResult:
        num = COPTER_MODE_NUM.get(mode)
        if num is None:
            return IntentResult(False, f"unsupported mode {mode}")
        r = self._command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num)
        if r.ok:
            # ArduCopter ACKs DO_SET_MODE only after the mode change succeeded; waiting for the next
            # 1 Hz HEARTBEAT would stall the agent loop for up to a second.
            self._mode = mode
        return r

    def arm_and_takeoff(self, alt_m: float) -> IntentResult:
        r = self.set_mode(FcMode.GUIDED)
        if not r.ok:
            return r
        r = self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if not r.ok:
            return IntentResult(False, f"arm: {r.reason}")
        self._armed = True  # ACCEPTED is sent after arming; the HEARTBEAT confirms within 1 s
        return self._command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, 0, 0, alt_m)

    def upload_mission(self, items: list[MissionItem]) -> IntentResult:
        """MISSION_COUNT → MISSION_REQUEST_INT(seq) → MISSION_ITEM_INT … → MISSION_ACK.

        Item 0 is a dummy home item (ArduPilot convention); waypoints follow.
        """
        wire = [(mav.MAV_CMD_NAV_WAYPOINT, 0.0, EN(0, 0), 0.0)]
        wire += [(mav.MAV_CMD_NAV_WAYPOINT, 0.0, it.pos, it.alt_m) for it in items]
        r = self._upload(wire, mav.MAV_MISSION_TYPE_MISSION)
        if r.ok:
            self._count, self._seq = len(items), 0
        return r

    def upload_fence(self, polygon: list[EN]) -> IntentResult:
        n = float(len(polygon))
        wire = [(mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, n, p, 0.0) for p in polygon]
        return self._upload(wire, mav.MAV_MISSION_TYPE_FENCE)

    def _upload(self, wire: list[tuple[int, float, EN, float]], mission_type: int) -> IntentResult:
        self._mission_req, self._mission_ack = None, None
        self.conn.mav.mission_count_send(self.target, 1, len(wire), mission_type)
        sent: set[int] = set()
        deadline = self.clock() + 3.0 + 0.05 * len(wire)
        frame = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if mission_type == mav.MAV_MISSION_TYPE_MISSION \
            else mav.MAV_FRAME_GLOBAL
        while self.clock() < deadline:
            self.poll()
            if self._mission_ack is not None:
                ok = self._mission_ack == mav.MAV_MISSION_ACCEPTED
                return IntentResult(ok, f"ack {self._mission_ack}")
            if self._mission_req is not None:
                seq = self._mission_req
                self._mission_req = None
                if not 0 <= seq < len(wire):
                    continue
                cmd, p1, pos, alt = wire[seq]
                ll = self.frame.to_latlon(pos)
                # Waypoint: hold 0 s, acceptance 2 m, yaw unchanged. Fence vertex: param1 = vertex count.
                params = (0.0, 2.0, 0.0, math.nan) if cmd == mav.MAV_CMD_NAV_WAYPOINT else (p1, 0.0, 0.0, 0.0)
                self.conn.mav.mission_item_int_send(self.target, 1, seq, frame, cmd, 0, 1, *params,
                                                    int(ll.lat * 1e7), int(ll.lon * 1e7), alt, mission_type)
                sent.add(seq)
            time.sleep(0.005)
        return IntentResult(False, f"upload timeout ({len(sent)}/{len(wire)} sent)")

    def _resolve_param(self, name: str) -> tuple[str, float]:
        """Name and unit scale of a canonical parameter on the connected FC."""
        if name not in PARAM_RENAMES:
            return name, 1.0
        if self._renamed_params is None:
            for cand in ("MAV_SYSID", "SYSID_THISMAV"):  # one probe per FC decides the naming scheme
                self._param_values.pop(cand, None)
                self.conn.mav.param_request_read_send(self.target, 1, cand.encode(), -1)
                if self._wait(partial(self._param_values.__contains__, cand), self.ack_timeout):
                    self._renamed_params = cand == "MAV_SYSID"
                    break
            else:
                return name, 1.0  # FC not answering: try the canonical name and let read-back fail
        return PARAM_RENAMES[name] if self._renamed_params else (name, 1.0)

    def set_params(self, params: dict[str, float]) -> IntentResult:
        """PARAM_SET each value and wait for the matching PARAM_VALUE (read-back)."""
        failed = []
        for canonical, v in params.items():
            name, scale = self._resolve_param(canonical)
            value = float(v) * scale
            self._param_values.pop(name, None)
            self.conn.mav.param_set_send(self.target, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32)
            ok = self._wait(partial(self._param_values.__contains__, name), self.ack_timeout)
            if not ok or abs(self._param_values[name] - value) > 1e-3 * max(1.0, abs(value)):
                failed.append(name)
        return IntentResult(not failed, "" if not failed else "read-back failed: " + ",".join(failed[:6]))

    def goto(self, pos: EN, alt_m: float, speed_mps: float | None = None) -> IntentResult:
        if self._mode is not FcMode.GUIDED:
            r = self.set_mode(FcMode.GUIDED)
            if not r.ok:
                return r
        if speed_mps is not None:
            self._command(mav.MAV_CMD_DO_CHANGE_SPEED, 1, speed_mps, -1, wait=False)
        ll = self.frame.to_latlon(pos)
        self.conn.mav.set_position_target_global_int_send(
            0, self.target, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, POSITION_ONLY_MASK,
            int(ll.lat * 1e7), int(ll.lon * 1e7), alt_m, 0, 0, 0, 0, 0, 0, 0, 0)
        return IntentResult(True)

    def set_servo(self, channel: int, pwm: int) -> IntentResult:
        return self._command(mav.MAV_CMD_DO_SET_SERVO, channel, pwm, wait=False)

    def companion_heartbeat(self) -> None:
        self.conn.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0,
                                     mav.MAV_STATE_ACTIVE)

    def proxy_gcs_heartbeat(self) -> None:
        """GCS heartbeat for FS_GCS, sent only while the GCS is heard over LoRa (HeartbeatProxy).

        mavlink-router must not forward it to the network endpoint (BlockMsgIdOut / filter on
        the GCS endpoint), otherwise the GCS would see a second "GCS".
        """
        m = self.conn.mav
        sys0, comp0 = m.srcSystem, m.srcComponent
        try:
            m.srcSystem, m.srcComponent = self.gcs_sysid, GCS_COMP
            m.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
        finally:
            m.srcSystem, m.srcComponent = sys0, comp0
