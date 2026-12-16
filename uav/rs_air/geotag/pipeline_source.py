"""Frame source fed by the scout's on-board detector, ``nidar_pipeline`` (``uav/edge``), over local UDP.

``nidar_pipeline`` runs the person detector on the Jetson GPU and tags every frame with the vehicle pose
interpolated at the frame's capture time. It sends one JSON datagram per frame (contract:
docs/reference/protocol.md section 5). This source keeps the newest datagram, turns its pose into a
:class:`~rs_air.geotag.projection.Pose`, and projects each person detection to the ground with
:func:`~rs_air.geotag.projection.ground_fix`. The tracker and the reports are the same as for every other source.

Why the datagram's pose and not the FC pose ``SurveyBehaviour`` passes in: the detector result arrives 0.1-0.3 s
after capture. At 10 m/s the latest pose is then 1-3 m away from where the frame was taken (Gazebo Test A:
2.4 m mean error with the result-time pose, 0.6 m with the capture-time pose). The passed pose is used only for
its ground speed (the timing term of ``sigma_m``).
"""

from __future__ import annotations

import json
import logging
import math
import socket
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import Any, Literal

import numpy as np
from rs_common.geo import LatLon, LocalFrame

from .projection import CameraModel, Pose, PoseUncertainty, ground_fix
from .tracker import FrameDetection

logger = logging.getLogger(__name__)

PROTOCOL_VERSION = 1
MAX_DATAGRAM = 65535

# ENU <-> NED axis swap (symmetric, its own inverse) and FRD -> FLU body axes.
_T_ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_D_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def quat_to_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        raise ValueError("zero quaternion")
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def euler_from_q_enu_flu(q_wxyz: Sequence[float]) -> tuple[float, float, float]:
    """Attitude as ``nidar_pipeline`` sends it (FLU body in ENU, the MAVROS convention) -> roll, pitch, yaw (rad)
    of the FRD body in NED (ZYX aerospace, yaw 0 = north, clockwise positive), as :class:`Pose` wants."""
    r_ned_frd = _T_ENU_NED @ quat_to_matrix(*q_wxyz) @ _D_FLU_FRD
    pitch = -math.asin(max(-1.0, min(1.0, r_ned_frd[2, 0])))
    roll = math.atan2(r_ned_frd[2, 1], r_ned_frd[2, 2])
    yaw = math.atan2(r_ned_frd[1, 0], r_ned_frd[0, 0])
    return roll, pitch, yaw


@dataclass(frozen=True, slots=True)
class PipelineFrame:
    """One parsed datagram."""

    frame: int
    t_capture_unix: float
    width_px: int
    height_px: int
    dets: tuple[tuple[float, float, float, float, float, int], ...]  # x1, y1, x2, y2, conf, class
    lat: float | None        # pose at capture; None when the pipeline had no GPS/attitude for this frame
    lon: float | None
    rel_alt_m: float | None
    q_enu_flu: tuple[float, float, float, float] | None

    @property
    def has_pose(self) -> bool:
        return self.lat is not None and self.q_enu_flu is not None and self.rel_alt_m is not None


def _num(v: Any) -> float:
    if isinstance(v, bool) or not isinstance(v, int | float) or not math.isfinite(v):
        raise ValueError(f"not a finite number: {v!r}")
    return float(v)


def parse_message(data: bytes) -> PipelineFrame:
    """Decode and validate one datagram. Raises ValueError on anything malformed."""
    try:
        m = json.loads(data)
    except (UnicodeDecodeError, json.JSONDecodeError) as err:
        raise ValueError(f"not JSON: {err}") from err
    if not isinstance(m, dict) or m.get("v") != PROTOCOL_VERSION:
        raise ValueError(f"unsupported message version {m.get('v') if isinstance(m, dict) else None!r}")
    try:
        w, h = (int(_num(x)) for x in m["image_wh"])
        dets = []
        for d in m["dets"]:
            x1, y1, x2, y2, conf, cls = d
            dets.append((_num(x1), _num(y1), _num(x2), _num(y2), _num(conf), int(_num(cls))))
        pose = m.get("pose") or {}
        lat = lon = rel = None
        q = None
        if pose.get("global_status") == "ok" and pose.get("local_status") == "ok":
            lat, lon, _alt = (_num(x) for x in pose["lat_lon_alt"])
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                raise ValueError(f"invalid coordinate {lat}, {lon}")
            rel = _num(pose["rel_alt_m"])
            qw, qx, qy, qz = (_num(x) for x in pose["q_enu_body_wxyz"])
            if abs(math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz) - 1.0) > 0.1:
                raise ValueError("attitude quaternion is not unit length")
            q = (qw, qx, qy, qz)
        return PipelineFrame(frame=int(_num(m["frame"])), t_capture_unix=_num(m["t_capture_ns"]) / 1e9,
                             width_px=w, height_px=h, dets=tuple(dets), lat=lat, lon=lon, rel_alt_m=rel,
                             q_enu_flu=q)
    except (KeyError, TypeError, ValueError) as err:
        raise ValueError(f"bad message: {err}") from err


def bind_udp(listen: str) -> socket.socket:
    host, _, port = listen.rpartition(":")
    # No SO_REUSEADDR: a second listener (a stale rs_air) must fail to bind loudly, not share the port and
    # silently take some of the frames. UDP has no TIME_WAIT, so a restart can bind again at once.
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((host, int(port)))
    s.setblocking(False)
    return s


class PipelineFrameSource:
    """``nidar_pipeline`` datagrams -> ground detections, callable with the current FC pose.

    Args:
        cam: intrinsics and mount (``config.camera``); datagrams for another image size are refused.
        frame: the mission's local frame (lat/lon -> east/north).
        unc: pose and pixel uncertainty for each fix's sigma.
        sock: bound non-blocking UDP socket (:func:`bind_udp`).
        unix_time: wall clock, seconds; the pipeline stamps frames with the same host clock.
        classes: model classes that are people.
        contact_point: ``center`` = box centre (nadir); ``bottom`` = bottom centre, the feet (oblique camera).
        max_off_nadir_deg, min_confidence: as for the camera source.
        max_age_s: frames whose datagram arrives later than this after capture are skipped.
        stale_s: no datagram for this long clears ``ok``.
    """

    def __init__(self, cam: CameraModel, frame: LocalFrame, unc: PoseUncertainty, sock: socket.socket,
                 unix_time: Callable[[], float], classes: Sequence[int] = (0, 1),
                 contact_point: Literal["center", "bottom"] = "center", max_off_nadir_deg: float = 55.0,
                 min_confidence: float = 0.3, max_age_s: float = 1.0, stale_s: float = 2.0) -> None:
        self.cam = cam
        self.frame = frame
        self.unc = unc
        self.sock = sock
        self.unix_time = unix_time
        self.classes = frozenset(classes)
        self.contact_point = contact_point
        self.max_off_nadir_deg = max_off_nadir_deg
        self.min_confidence = min_confidence
        self.max_age_s = max_age_s
        self.stale_s = stale_s
        self.last_rx: float | None = None
        self.pending: PipelineFrame | None = None  # newest frame received and not yet projected
        self.pose_ok = False
        self.size_mismatch = False
        # counters (logged, and read by tests)
        self.received = 0
        self.bad = 0
        self.frames = 0
        self.stale_frames = 0
        self.no_pose_frames = 0
        self.detections = 0
        self.superseded = 0

    # The frames set the pace (one datagram per camera frame): the survey loop asks on every tick, it must not
    # sample them at its own rate (that would drop frames whenever the two rates beat against each other).
    paced = True

    @property
    def alive(self) -> bool:
        """Valid datagrams keep arriving (a pose is not needed): the pipeline process is producing frames."""
        self._drain()
        return self.last_rx is not None and self.unix_time() - self.last_rx < self.stale_s

    @property
    def ok(self) -> bool:
        """Healthy: frames keep arriving, carry a pose and have the configured size. Reads the socket itself, so
        the health bit is right on the ground too (the survey loop only projects when armed and airborne)."""
        self._drain()
        fresh = self.last_rx is not None and self.unix_time() - self.last_rx < self.stale_s
        return fresh and self.pose_ok and not self.size_mismatch

    def close(self) -> None:
        self.sock.close()

    def stats(self) -> dict[str, int | bool]:
        """Counters for the field log (see SurveyBehaviour): why frames were or were not projected."""
        return {"ok": self.ok, "received": self.received, "projected": self.frames, "late": self.stale_frames,
                "no_pose": self.no_pose_frames, "superseded": self.superseded, "bad": self.bad, "size_mismatch": self.size_mismatch,
                "detections": self.detections}

    def _drain(self) -> None:
        """Read every waiting datagram; keep the newest valid one in ``pending`` and update the health state."""
        got = False
        while True:
            try:
                data = self.sock.recv(MAX_DATAGRAM)
            except (BlockingIOError, InterruptedError):
                break
            self.received += 1
            try:
                msg = parse_message(data)
            except ValueError as err:
                self.bad += 1
                if self.bad == 1 or self.bad % 100 == 0:
                    logger.warning("bad pipeline datagram", extra={"error": str(err), "bad": self.bad})
                continue
            self.last_rx = self.unix_time()   # only a valid frame shows the pipeline is alive
            # The newest arrival wins (loopback keeps order). Not the newest capture stamp: if the host clock is
            # stepped back (a Jetson has no RTC; chrony/GPS time can jump) a stamp comparison would ignore every new
            # frame until the clock caught up.
            if self.pending is not None:
                self.superseded += 1   # a frame that came in before the last one was projected: lost to the tracker
            self.pending = msg
            got = True
        if not got or self.pending is None:
            return
        m = self.pending
        mismatch = (m.width_px, m.height_px) != (self.cam.cfg.width_px, self.cam.cfg.height_px)
        if mismatch and not self.size_mismatch:
            logger.error("pipeline frame size does not match config.camera; not projecting",
                         extra={"frame": f"{m.width_px}x{m.height_px}",
                                "config": f"{self.cam.cfg.width_px}x{self.cam.cfg.height_px}"})
        self.size_mismatch = mismatch
        if not m.has_pose and (self.pose_ok or self.no_pose_frames == 0):
            logger.warning("pipeline frames carry no pose (no GPS fix or attitude yet)", extra={"frame": m.frame})
        if not m.has_pose:
            self.no_pose_frames += 1
        self.pose_ok = m.has_pose

    def __call__(self, pose: Pose) -> list[FrameDetection]:
        self._drain()
        msg, self.pending = self.pending, None
        if msg is None or self.size_mismatch or not msg.has_pose:
            return []
        age = self.unix_time() - msg.t_capture_unix
        if age > self.max_age_s or age < -1.0:   # late, or stamped in the future (the host clock was stepped)
            self.stale_frames += 1
            logger.debug("late pipeline frame skipped", extra={"frame": msg.frame, "age_s": round(age, 3)})
            return []
        assert msg.lat is not None and msg.lon is not None and msg.rel_alt_m is not None and msg.q_enu_flu
        en = self.frame.to_en(LatLon(msg.lat, msg.lon))
        roll, pitch, yaw = euler_from_q_enu_flu(msg.q_enu_flu)
        at_capture = Pose(en.e, en.n, msg.rel_alt_m, roll, pitch, yaw, pose.gs)
        self.frames += 1
        out: list[FrameDetection] = []
        for x1, y1, x2, y2, conf, cls in msg.dets:
            if cls not in self.classes or conf < self.min_confidence:
                continue
            u = (x1 + x2) / 2
            v = y2 if self.contact_point == "bottom" else (y1 + y2) / 2
            if not 0 <= u < msg.width_px:
                continue
            v = min(max(v, 0.0), msg.height_px - 1e-3)  # a box touching the bottom edge has y2 == height
            fix = ground_fix(self.cam, u, v, at_capture, self.unc, self.max_off_nadir_deg)
            if fix is not None:
                out.append(FrameDetection(fix.pos, fix.sigma_m, conf))
        self.detections += len(out)
        return out
