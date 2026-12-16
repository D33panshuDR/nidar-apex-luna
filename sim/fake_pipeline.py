"""Stand-in for the scout's nidar_pipeline in SITL: SITL pose -> simulated detections -> the same UDP datagrams.

    python sim/fake_pipeline.py --fc tcp:127.0.0.1:5762 --air-config sim/jetson --to 127.0.0.1:14600

There is no camera in SITL. This process plays the detector: every 1/fps s it takes the pose at "capture"
(ATTITUDE_QUATERNION + GLOBAL_POSITION_INT from its own MAVLink link, like nidar_pipeline's), projects the people in
``survey.sim_targets`` into the camera of ``config.camera``, adds pixel noise and misses, and sends the frame
``--latency`` seconds later (the detector's inference time), in the exact format of docs/reference/protocol.md
section 5. rs_air (``survey.detector: pipeline``) cannot tell it from the real pipeline, so this tests the
integration, the timing (the frame's pose, not the pose at arrival) and the GCS chain end to end.
"""
from __future__ import annotations

import argparse
import heapq
import itertools
import json
import math
import random
import signal
import socket
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "shared/py"), str(ROOT / "uav")]

from pymavlink import mavutil
from rs_air.geotag.projection import CameraModel, Pose
from rs_common.config import load_air, load_fleet
from rs_common.geo import EN, LatLon, LocalFrame

ATTITUDE_QUATERNION = 31
GLOBAL_POSITION_INT = 33

# LEAF-YOLO-s 640x384 on VisDrone val (547 images, 13,144 visible people; Detection/sim/docs/RESULTS.md):
# per-frame recall by the person's height in pixels AT THE DETECTOR INPUT. (bin centre px, recall)
RECALL_CURVE = ((4.0, 0.194), (6.0, 0.301), (8.0, 0.408), (10.5, 0.477), (14.0, 0.619), (19.0, 0.716),
                (26.0, 0.776), (37.5, 0.842), (60.0, 0.886))


def ned_frd_to_enu_flu(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    """Same conversion as uav/edge/src/pipeline/mavlink_source.cpp NedFrdToEnuFlu."""
    def mul(a, b):  # type: ignore[no-untyped-def]
        aw, ax, ay, az = a
        bw, bx, by, bz = b
        return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)
    h = math.sqrt(0.5)
    r = mul(mul((0.0, h, h, 0.0), q), (0.0, 1.0, 0.0, 0.0))
    n = math.sqrt(sum(c * c for c in r)) * (1 if r[0] >= 0 else -1)
    return (r[0] / n, r[1] / n, r[2] / n, r[3] / n)


def recall_at(height_px: float) -> float:
    """Measured per-frame recall for a person ``height_px`` tall at the detector input (flat below/above the curve)."""
    xs = [c[0] for c in RECALL_CURVE]
    ys = [c[1] for c in RECALL_CURVE]
    if height_px <= xs[0]:
        return ys[0] * height_px / xs[0]
    if height_px >= xs[-1]:
        return ys[-1]
    for (x0, y0), (x1, y1) in itertools.pairwise(RECALL_CURVE):
        if x0 <= height_px <= x1:
            return y0 + (y1 - y0) * (height_px - x0) / (x1 - x0)
    return ys[-1]


class GaussMarkov:
    """First-order Gauss-Markov error: stationary std ``sigma``, correlation time ``tau`` (s). Started from the
    stationary distribution, so a run does not begin error-free."""

    def __init__(self, rng: random.Random, sigma: float, tau: float) -> None:
        self.rng, self.sigma, self.tau = rng, sigma, tau
        self.x = rng.gauss(0.0, sigma) if sigma > 0 else 0.0
        self.t: float | None = None

    def at(self, t: float) -> float:
        if self.sigma <= 0:
            return 0.0
        if self.t is not None and t > self.t:
            a = math.exp(-(t - self.t) / self.tau)
            self.x = a * self.x + math.sqrt(1 - a * a) * self.rng.gauss(0.0, self.sigma)
        self.t = t if self.t is None else max(self.t, t)
        return self.x


def quat_ned_frd(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def euler_ned_frd(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fc", default="tcp:127.0.0.1:5762", help="pymavlink URL of a spare SITL port (SERIAL1)")
    ap.add_argument("--config", type=Path, default=ROOT / "config", help="directory with fleet.yaml")
    ap.add_argument("--air-config", type=Path, required=True, help="directory with air.yaml (camera, sim_targets)")
    ap.add_argument("--to", default="127.0.0.1:14600", help="rs_air's survey.pipeline_listen")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--latency", type=float, default=0.2, help="capture -> result delay, seconds")
    ap.add_argument("--pixel-noise", type=float, default=2.0, help="1-sigma, pixels")
    ap.add_argument("--recall", type=float, default=None,
                    help="flat per-frame recall; default: the measured curve by person size (RECALL_CURVE)")
    ap.add_argument("--det-width", type=int, default=640, help="detector input width, px (sets the person size)")
    ap.add_argument("--false-per-frame", type=float, default=0.05, help="mean false positives per frame")
    ap.add_argument("--seed", type=int, default=1)
    # Error of the pose the pipeline reports (the detector projects with the true SITL pose). Defaults: the Detection
    # sim's 'nominal' preset. ASSUMED values, not measured on the drones' GNSS/barometer.
    ap.add_argument("--gnss-sigma-m", type=float, default=1.2, help="per axis, Gauss-Markov")
    ap.add_argument("--gnss-tau-s", type=float, default=60.0)
    ap.add_argument("--baro-sigma-m", type=float, default=1.5, help="height bias")
    ap.add_argument("--baro-tau-s", type=float, default=300.0)
    ap.add_argument("--att-sigma-deg", type=float, default=0.3, help="roll and pitch")
    ap.add_argument("--att-tau-s", type=float, default=3.0)
    ap.add_argument("--yaw-sigma-deg", type=float, default=1.0)
    ap.add_argument("--yaw-tau-s", type=float, default=60.0)
    ap.add_argument("--boresight-deg", type=float, default=0.3, help="static camera-mount error per axis")
    ap.add_argument("--no-noise", action="store_true", help="perfect pose (plumbing check)")
    args = ap.parse_args()
    if args.no_noise:
        args.gnss_sigma_m = args.baro_sigma_m = args.att_sigma_deg = args.yaw_sigma_deg = args.boresight_deg = 0.0

    cfg = load_air(args.air_config)
    origin = load_fleet(args.config).mission_origin.latlon()
    frame = LocalFrame(origin)
    w, h = cfg.camera.width_px, cfg.camera.height_px
    targets = [frame.to_en(LatLon(t.lat, t.lon)) for t in cfg.survey.sim_targets]
    if not targets:
        sys.exit(f"no survey.sim_targets in {args.air_config / 'air.yaml'}")
    rng = random.Random(args.seed)
    bs = [rng.gauss(0.0, args.boresight_deg) if args.boresight_deg > 0 else 0.0 for _ in range(3)]
    cam_true = CameraModel(cfg.camera.model_copy(update={
        "mount_roll_deg": cfg.camera.mount_roll_deg + bs[0], "mount_pitch_deg": cfg.camera.mount_pitch_deg + bs[1],
        "mount_yaw_deg": cfg.camera.mount_yaw_deg + bs[2]}))
    err = {"e": GaussMarkov(rng, args.gnss_sigma_m, args.gnss_tau_s), "n": GaussMarkov(rng, args.gnss_sigma_m, args.gnss_tau_s),
           "h": GaussMarkov(rng, args.baro_sigma_m, args.baro_tau_s),
           "roll": GaussMarkov(rng, math.radians(args.att_sigma_deg), args.att_tau_s),
           "pitch": GaussMarkov(rng, math.radians(args.att_sigma_deg), args.att_tau_s),
           "yaw": GaussMarkov(rng, math.radians(args.yaw_sigma_deg), args.yaw_tau_s)}
    host, _, port = args.to.rpartition(":")
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    print(f"fake_pipeline: waiting for the autopilot on {args.fc}", flush=True)
    deadline = time.monotonic() + 60
    while True:  # SITL opens SERIAL1 only after SERIAL0 is connected and the autopilot has booted
        try:
            fc = mavutil.mavlink_connection(args.fc, source_system=1, source_component=196)
            break
        except ConnectionRefusedError:
            if time.monotonic() > deadline:
                raise
            time.sleep(1)
    fc.wait_heartbeat(timeout=60)
    for msg_id, hz in ((ATTITUDE_QUATERNION, 50), (GLOBAL_POSITION_INT, 20)):
        fc.mav.command_long_send(fc.target_system, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                 msg_id, 1e6 / hz, 0, 0, 0, 0, 0)
    print(f"fake_pipeline: {len(targets)} people, {w}x{h} camera, {args.fps:g} fps, latency {args.latency:g} s "
          f"-> {args.to}; pose error gnss {args.gnss_sigma_m:g} m/axis, baro {args.baro_sigma_m:g} m, "
          f"att {args.att_sigma_deg:g} deg, yaw {args.yaw_sigma_deg:g} deg, mount {bs[0]:.2f}/{bs[1]:.2f}/{bs[2]:.2f} deg",
          flush=True)

    stop = False

    def _stop(*_: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    gpos = None
    att_q: tuple[float, float, float, float] | None = None
    pending: list[tuple[float, int, bytes]] = []  # (send at, frame id, datagram)
    next_frame = time.time()
    fid = 0
    sent = 0
    while not stop:
        m = fc.recv_match(type=["ATTITUDE_QUATERNION", "GLOBAL_POSITION_INT"], blocking=True, timeout=0.01)
        if m is not None:
            if m.get_type() == "ATTITUDE_QUATERNION":
                att_q = (m.q1, m.q2, m.q3, m.q4)
            else:
                gpos = m
        now = time.time()
        while pending and pending[0][0] <= now:
            _, _, data = heapq.heappop(pending)
            out.sendto(data, (host, int(port)))
            sent += 1
        if now < next_frame or att_q is None or gpos is None:
            continue
        next_frame = now + 1.0 / args.fps
        lat, lon, rel = gpos.lat / 1e7, gpos.lon / 1e7, gpos.relative_alt / 1000.0
        en = frame.to_en(LatLon(lat, lon))
        r_, p_, y_ = euler_ned_frd(att_q)
        pose = Pose(en.e, en.n, rel, r_, p_, y_)  # truth (SITL's own estimate): used to see the people
        dets = []
        if rel > 2.0:
            for t in targets:
                px = cam_true.project_to_pixel(t, pose)
                if px is None:
                    continue
                rng_m = math.dist((t.e, t.n, 0.0), (en.e, en.n, rel))
                off = math.acos(min(1.0, rel / max(rng_m, 0.1)))  # angle between the ray and the vertical
                height_px = cam_true.fx * 1.7 * math.sin(off) / rng_m * args.det_width / w
                p_det = args.recall if args.recall is not None else recall_at(height_px)
                if rng.random() > p_det:
                    continue
                u = px[0] + rng.gauss(0, args.pixel_noise)
                v = px[1] + rng.gauss(0, args.pixel_noise)
                half = max(3.0, 0.3 * cam_true.fx / rng_m)  # ~0.6 m wide person
                dets.append([u - half, v - half, u + half, v + half, round(rng.uniform(0.55, 0.95), 3), 0])
            if rng.random() < args.false_per_frame:
                u, v = rng.uniform(0, w), rng.uniform(0, h)
                dets.append([u - 5, v - 5, u + 5, v + 5, round(rng.uniform(0.3, 0.6), 3), 0])
        dets = [d for d in dets if 0 <= (d[0] + d[2]) / 2 < w and 0 <= (d[1] + d[3]) / 2 < h]
        dets.sort(key=lambda d: -d[4])
        # The pose the pipeline would report: truth plus the GNSS, barometer, attitude, yaw errors.
        east_r, north_r = en.e + err["e"].at(now), en.n + err["n"].at(now)
        ll = frame.to_latlon(EN(east_r, north_r))
        rel_r = rel + err["h"].at(now)
        q = ned_frd_to_enu_flu(quat_ned_frd(r_ + err["roll"].at(now), p_ + err["pitch"].at(now), y_ + err["yaw"].at(now)))
        msg = {"v": 1, "frame": fid, "t_capture_ns": int(now * 1e9), "image_wh": [w, h], "dets": dets,
               "pose": {"local_status": "ok", "global_status": "ok", "p_enu": [east_r, north_r, rel_r],
                        "q_enu_body_wxyz": list(q), "lat_lon_alt": [ll.lat, ll.lon, gpos.alt / 1000.0],
                        "rel_alt_m": rel_r}}
        heapq.heappush(pending, (now + args.latency, fid, json.dumps(msg).encode()))
        fid += 1
        if fid % int(10 * args.fps) == 0:
            print(f"fake_pipeline: {fid} frames, {sent} sent, alt {rel:.1f} m, {len(dets)} dets in the last", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
