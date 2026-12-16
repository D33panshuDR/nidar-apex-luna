"""PipelineFrameSource: nidar_pipeline datagrams -> ground detections (real UDP socket, real projection)."""
import json
import math
import socket

import numpy as np
import pytest
from rs_air.geotag.pipeline_source import (
    PipelineFrameSource,
    bind_udp,
    euler_from_q_enu_flu,
    parse_message,
)
from rs_air.geotag.projection import CameraModel, Pose, PoseUncertainty, rot_zyx
from rs_air.geotag.survey import make_frame_source
from rs_common.config import AirConfig, CameraConfig, SurveyConfig
from rs_common.geo import EN, LatLon, LocalFrame

ORIGIN = LatLon(-35.363262, 149.165237)
FRAME = LocalFrame(ORIGIN)
CFG = CameraConfig(width_px=640, height_px=384, hfov_deg=60)
NOW = 1_800_000_000.0
FC_POSE = Pose(e=0.0, n=0.0, alt=30.0, roll=0.0, pitch=0.0, yaw=0.0, gs=10.0)


# ---------------------------------------------------------------- the C++ attitude convention, re-implemented
def qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def q_ned_frd(roll, pitch, yaw):
    """ZYX Euler -> quaternion, as ArduPilot's ATTITUDE_QUATERNION carries it."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def ned_frd_to_enu_flu(q):
    """mavlink_source.cpp NedFrdToEnuFlu: q_enu_flu = q_enu_ned * q_ned_frd * q_frd_flu."""
    h = math.sqrt(0.5)
    r = qmul(qmul((0.0, h, h, 0.0), q), (0.0, 1.0, 0.0, 0.0))
    n = math.sqrt(sum(c * c for c in r)) * (1 if r[0] >= 0 else -1)
    return tuple(c / n for c in r)


@pytest.mark.parametrize("rpy_deg", [(0, 0, 0), (5, -3, 30), (-10, 8, 170), (2, 15, -95), (0, 0, -179)])
def test_attitude_from_the_pipeline_quaternion_matches_the_fc_euler_angles(rpy_deg):
    roll, pitch, yaw = (math.radians(a) for a in rpy_deg)

    r, p, y = euler_from_q_enu_flu(ned_frd_to_enu_flu(q_ned_frd(roll, pitch, yaw)))

    assert (r, p) == pytest.approx((roll, pitch), abs=1e-9)
    assert math.remainder(y - yaw, 2 * math.pi) == pytest.approx(0.0, abs=1e-9)


# ---------------------------------------------------------------- datagram helpers
ORIGIN_EN = EN(0.0, 0.0)


def msg(dets, *, en=ORIGIN_EN, alt=30.0, rpy=(0.0, 0.0, 0.0), t=NOW - 0.2, wh=(640, 384), pose=True, frame=1):
    ll = FRAME.to_latlon(en)
    p = {"local_status": "ok", "global_status": "ok", "p_enu": [en.e, en.n, alt],
         "q_enu_body_wxyz": list(ned_frd_to_enu_flu(q_ned_frd(*rpy))),
         "lat_lon_alt": [ll.lat, ll.lon, 584.0 + alt], "rel_alt_m": alt}
    if not pose:
        p = {"local_status": "ok", "global_status": "empty", "q_enu_body_wxyz": [1, 0, 0, 0]}
    return json.dumps({"v": 1, "frame": frame, "t_capture_ns": int(t * 1e9), "image_wh": list(wh),
                       "dets": [list(d) for d in dets], "pose": p}).encode()


def box(u, v, conf=0.9, cls=0, half=10):
    return (u - half, v - half, u + half, v + half, conf, cls)


@pytest.fixture
def link():
    rx = bind_udp("127.0.0.1:0")
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = rx.getsockname()
    clock = {"t": NOW}

    def make(cam_cfg=CFG, **kw):
        return PipelineFrameSource(CameraModel(cam_cfg), FRAME, PoseUncertainty(), rx, lambda: clock["t"], **kw)

    def send(data: bytes):
        tx.sendto(data, addr)

    yield make, send, clock
    rx.close()
    tx.close()


def recv_all(src, pose=FC_POSE):
    # The datagram is on the loopback queue at once; poll a few times to be safe on a loaded machine.
    for _ in range(50):
        out = src(pose)
        if out or src.received:
            return out
        import time
        time.sleep(0.01)
    return []


# ---------------------------------------------------------------- behaviour
def test_centre_detection_at_nadir_lands_under_the_capture_pose_not_the_fc_pose(link):
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], en=EN(40.0, 25.0)))

    (d,) = recv_all(src, pose=FC_POSE)  # FC pose says (0, 0): the frame was taken at (40, 25)

    assert d.pos.dist(EN(40.0, 25.0)) < 0.05
    assert d.conf == pytest.approx(0.9)
    assert src.ok


def test_pixel_right_of_centre_lands_east_when_heading_north(link):
    make, send, _ = link
    src = make()
    send(msg([box(480, 192)]))

    (d,) = recv_all(src)

    assert d.pos.e == pytest.approx(30.0 * 160 / CameraModel(CFG).fx, abs=0.05)
    assert abs(d.pos.n) < 0.05


def test_45_degree_mount_looks_forward_like_the_scout_camera(link):
    """mount_pitch_deg 45 = the Detection sim's rot_bc(45): optical axis forward-down, image-down backward."""
    make, send, _ = link
    cfg = CameraConfig(width_px=640, height_px=384, hfov_deg=60, mount_pitch_deg=45)
    cam = CameraModel(cfg)
    el = math.radians(45)
    assert cam.R_bc[:, 2] == pytest.approx([math.cos(el), 0, math.sin(el)])
    assert cam.R_bc[:, 1] == pytest.approx([-math.sin(el), 0, math.cos(el)])
    src = make(cam_cfg=cfg)
    send(msg([box(320, 192)], rpy=(0.0, 0.0, math.radians(90))))  # heading east

    (d,) = recv_all(src)

    assert d.pos.e == pytest.approx(30.0, abs=0.05)  # 30 m ahead at 30 m height, 45 deg
    assert abs(d.pos.n) < 0.05


def test_bottom_contact_point_uses_the_feet(link):
    make, send, _ = link
    src = make(contact_point="bottom")
    send(msg([(310, 150, 330, 192, 0.9, 0)]))  # box bottom on the image centre row

    (d,) = recv_all(src)

    assert d.pos.dist(EN(0.0, 0.0)) < 0.05


def test_box_on_the_bottom_edge_is_kept(link):
    make, send, _ = link
    src = make(contact_point="bottom")
    send(msg([(310, 360, 330, 384, 0.9, 0)]))

    assert len(recv_all(src)) == 1


def test_other_classes_and_weak_detections_are_ignored(link):
    make, send, _ = link
    src = make(classes=(0, 1), min_confidence=0.3)
    send(msg([box(100, 100, cls=3), box(200, 100, conf=0.1), box(300, 100, cls=1)]))

    assert len(recv_all(src)) == 1


def test_only_the_newest_frame_is_projected(link):
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], en=EN(1.0, 0.0), t=NOW - 0.3, frame=1))
    send(msg([box(320, 192)], en=EN(2.0, 0.0), t=NOW - 0.2, frame=2))
    send(msg([box(320, 192)], en=EN(3.0, 0.0), t=NOW - 0.1, frame=3))
    import time
    time.sleep(0.05)

    (d,) = src(FC_POSE)

    assert d.pos.e == pytest.approx(3.0, abs=0.05)
    assert src.received == 3 and src.frames == 1
    assert src(FC_POSE) == []  # nothing new


def test_late_frames_are_skipped(link):
    make, send, _ = link
    src = make(max_age_s=1.0)
    send(msg([box(320, 192)], t=NOW - 1.5))

    assert recv_all(src) == []
    assert src.stale_frames == 1


def test_frames_without_pose_clear_the_health_bit(link):
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], pose=False))

    assert recv_all(src) == []
    assert not src.ok and src.no_pose_frames == 1


def test_silence_clears_the_health_bit(link):
    make, send, clock = link
    src = make(stale_s=2.0)
    assert not src.ok  # nothing heard yet
    send(msg([]))
    recv_all(src)
    assert src.ok
    clock["t"] += 2.5

    assert not src.ok


def test_health_is_reported_on_the_ground_before_any_survey_step(link):
    """The survey loop only projects when armed and airborne; the DETECTOR bit must be right before take-off."""
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)]))
    import time
    for _ in range(50):
        if src.ok:
            break
        time.sleep(0.01)

    assert src.ok and src.frames == 0  # healthy, nothing projected yet
    (d,) = src(FC_POSE)  # the frame read by the health check is still projected by the next survey step
    assert d.pos.dist(EN(0.0, 0.0)) < 0.05


def test_stats_say_why_frames_were_not_projected(link):
    make, send, _ = link
    src = make(max_age_s=1.0)
    send(msg([box(320, 192)], t=NOW - 1.5))          # late
    send(msg([box(320, 192)], pose=False, frame=2))  # no pose
    send(b"junk")                                     # bad
    import time
    time.sleep(0.05)
    src(FC_POSE)

    st = src.stats()
    assert st["received"] == 3 and st["bad"] == 1 and st["projected"] == 0 and st["detections"] == 0
    assert st["no_pose"] >= 1 and st["ok"] is False


def test_survey_logs_detector_stats_periodically(link, caplog):
    import logging

    from fake_fc import ground_state
    from rs_air.geotag.survey import SurveyBehaviour
    make, _, _ = link
    src = make()
    survey = SurveyBehaviour(AirConfig(camera=CFG, survey=SurveyConfig(detector="pipeline")), FRAME, src, lambda r: None,
                             lambda: NOW)
    fcs = ground_state()   # on the ground: no frames are taken, the stats line still goes out
    with caplog.at_level(logging.INFO, logger="rs_air.geotag.survey"):
        survey.step(fcs, 0.0)
        survey.step(fcs, 5.0)    # not due yet
        survey.step(fcs, 10.5)

    assert sum(1 for r in caplog.records if r.getMessage() == "detector stats") == 2


def test_wrong_image_size_is_refused(link):
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], wh=(1280, 720)))

    assert recv_all(src) == []
    assert not src.ok and src.size_mismatch


def test_malformed_datagrams_are_counted_not_raised(link):
    make, send, _ = link
    src = make()
    send(b"not json")
    send(json.dumps({"v": 2}).encode())
    send(msg([box(320, 192)]))
    import time
    time.sleep(0.05)

    assert len(src(FC_POSE)) == 1
    assert src.bad == 2


@pytest.mark.parametrize("bad", [
    {"v": 1},
    {"v": 1, "frame": 1, "t_capture_ns": 1, "image_wh": [640, 384], "dets": [[1, 2, 3]], "pose": {}},
    {"v": 1, "frame": 1, "t_capture_ns": 1, "image_wh": [640, 384], "dets": [[1, 2, 3, 4, None, 0]], "pose": {}},
])
def test_parse_rejects_bad_fields(bad):
    with pytest.raises(ValueError):
        parse_message(json.dumps(bad).encode())


@pytest.mark.parametrize("field,value", [("q_enu_body_wxyz", [0, 0, 0, 0]), ("lat_lon_alt", [95.0, 149.0, 600.0]),
                                         ("rel_alt_m", None)])
def test_parse_rejects_a_bad_pose_instead_of_crashing_the_agent_later(field, value):
    m = json.loads(msg([box(320, 192)]))
    m["pose"][field] = value

    with pytest.raises(ValueError):
        parse_message(json.dumps(m).encode())


def test_a_real_datagram_from_nidar_pipeline_on_the_jetson_parses():
    """Captured from nidar_pipeline --publish-udp (TensorRT leaf-s-640x384, --fake-pose-hz) on nidar1, 2026-12-13."""
    from pathlib import Path
    data = (Path(__file__).parent / "data" / "pipeline_datagram_jetson.json").read_bytes()

    m = parse_message(data)

    assert (m.width_px, m.height_px) == (1280, 720) and m.has_pose
    assert len(m.dets) == 6 and {d[5] for d in m.dets} == {3}  # VisDrone class 3 = car: not a person
    roll, pitch, yaw = euler_from_q_enu_flu(m.q_enu_flu)  # identity in ENU/FLU = level, nose east
    assert (roll, pitch) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert yaw == pytest.approx(math.pi / 2)


def test_nan_position_from_the_pipeline_is_fine_when_lat_lon_is_valid():
    # nlohmann::json writes NaN as null: p_enu is null before the EKF has a local position.
    m = json.loads(msg([box(320, 192)]))
    m["pose"]["p_enu"] = [None, None, None]

    assert parse_message(json.dumps(m).encode()).has_pose


# ---------------------------------------------------------------- configuration
def test_make_frame_source_builds_the_pipeline_source():
    cfg = AirConfig(camera=CFG, survey=SurveyConfig(detector="pipeline", pipeline_listen="127.0.0.1:0",
                                                    contact_point="bottom"))
    src = make_frame_source(cfg, FRAME, lambda: 0.0)

    assert isinstance(src, PipelineFrameSource)
    assert src.contact_point == "bottom" and not src.ok
    src.close()


def test_calibrated_intrinsics_override_the_field_of_view():
    cam = CameraModel(CameraConfig(width_px=640, height_px=384, fx_px=500, fy_px=502, cx_px=330, cy_px=190))

    assert (cam.fx, cam.fy, cam.cx, cam.cy) == (500, 502, 330, 190)
    r = cam.ray_ned(330, 190, Pose(0, 0, 30, 0, 0, 0))
    assert r == pytest.approx(np.array([0.0, 0.0, 1.0]))


def test_rot_zyx_matches_the_conversion_matrix():
    roll, pitch, yaw = 0.1, -0.2, 2.0
    r, p, y = euler_from_q_enu_flu(ned_frd_to_enu_flu(q_ned_frd(roll, pitch, yaw)))

    assert rot_zyx(r, p, y) == pytest.approx(rot_zyx(roll, pitch, yaw))


# ---------------------------------------------------------------- audit: loopholes found and closed
def test_a_clock_stepped_back_does_not_freeze_the_source(link):
    """A Jetson has no RTC: chrony/GPS time can step the clock back. The newest ARRIVAL wins, not the newest stamp."""
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], en=EN(1.0, 0.0), t=NOW + 5000, frame=1))   # stamped in the future
    send(msg([box(320, 192)], en=EN(2.0, 0.0), t=NOW - 0.1, frame=2))    # after the step: a normal stamp
    import time
    time.sleep(0.05)

    (d,) = src(FC_POSE)

    assert d.pos.e == pytest.approx(2.0, abs=0.05)


def test_a_frame_stamped_in_the_future_is_not_projected(link):
    make, send, _ = link
    src = make()
    send(msg([box(320, 192)], t=NOW + 50))

    assert recv_all(src) == []
    assert src.stale_frames == 1


def test_garbage_datagrams_do_not_keep_the_pipeline_looking_alive(link):
    make, send, clock = link
    src = make(stale_s=2.0)
    send(msg([box(320, 192)]))
    import time
    time.sleep(0.05)
    assert src.alive
    clock["t"] += 5.0
    send(b"garbage")
    time.sleep(0.05)

    assert not src.alive and not src.ok


def test_every_frame_is_asked_for_when_the_frames_set_the_pace(link):
    """10.8 fps from the pipeline against a 20 Hz tick: the old 10 Hz sampling dropped about a third of the frames."""
    import time

    from fake_fc import ground_state
    from rs_air.geotag.survey import SurveyBehaviour
    from rs_common.config import AirConfig, CameraConfig, SurveyConfig
    make, send, clock = link
    src = make()
    cfg = AirConfig(camera=CameraConfig(width_px=640, height_px=384, hfov_deg=60, detect_fps=10),
                    survey=SurveyConfig(detector="pipeline"))
    sb = SurveyBehaviour(cfg, FRAME, src, lambda r: None, lambda: clock["t"])
    fcs = ground_state(armed=True, alt_m=30.0)
    sent = 0
    next_frame = 0.0
    for tick in range(400):                    # 20 s at 20 Hz
        t = tick * 0.05
        clock["t"] = NOW + t
        while next_frame <= t:                 # the pipeline's frames at 10.8 fps
            send(msg([box(320, 192)], t=NOW + next_frame, frame=sent))
            sent += 1
            next_frame += 1 / 10.8
        time.sleep(0.001)
        sb.step(fcs, t)

    assert src.received == sent and src.frames >= sent - 1 and src.superseded <= 1
