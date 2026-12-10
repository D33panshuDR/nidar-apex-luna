"""CameraFrameSource glue and the camera/detector stubs (real projection, fake camera and detector)."""
import numpy as np
import pytest
from rs_air.geotag.camera import Frame, StubCamera
from rs_air.geotag.camera_source import CameraFrameSource
from rs_air.geotag.detector import PixelDetection, StubDetector
from rs_air.geotag.projection import CameraModel, Pose, PoseUncertainty
from rs_air.geotag.survey import make_frame_source
from rs_common.config import AirConfig, CameraConfig, SurveyConfig
from rs_common.geo import EN, LatLon, LocalFrame

CFG = CameraConfig(width_px=640, height_px=480, hfov_deg=60)
CAM = CameraModel(CFG)
NADIR = Pose(e=10.0, n=20.0, alt=30.0, roll=0.0, pitch=0.0, yaw=0.0)
NOW = 100.0


class FakeCamera:
    def __init__(self, frame: Frame | None, ok: bool = True) -> None:
        self.frame = frame
        self.ok = ok

    def grab(self) -> Frame | None:
        return self.frame

    def close(self) -> None:
        pass


class FakeDetector:
    def __init__(self, dets: list[PixelDetection], ok: bool = True) -> None:
        self.dets = dets
        self.ok = ok
        self.calls = 0

    def detect(self, frame: Frame) -> list[PixelDetection]:
        self.calls += 1
        return self.dets


def frame(w: int = 640, h: int = 480, t: float = NOW) -> Frame:
    return Frame(np.zeros((h, w, 3), dtype=np.uint8), t_capture=t, seq=1)


def source(cam, det, **kw) -> CameraFrameSource:
    return CameraFrameSource(cam, det, CAM, PoseUncertainty(), clock=lambda: NOW, **kw)


def test_centre_pixel_at_nadir_is_projected_straight_down():
    src = source(FakeCamera(frame()), FakeDetector([PixelDetection(320, 240, 0.9)]))

    (d,) = src(NADIR)

    assert d.pos.dist(EN(10.0, 20.0)) < 0.01
    assert d.conf == 0.9 and 0 < d.sigma_m < 5


def test_pixel_right_of_centre_lands_east_when_heading_north():
    src = source(FakeCamera(frame()), FakeDetector([PixelDetection(480, 240, 0.9)]))

    (d,) = src(NADIR)

    expected_e = 10.0 + 30.0 * (160 / CAM.fx)
    assert d.pos.e == pytest.approx(expected_e, abs=0.01) and d.pos.n == pytest.approx(20.0, abs=0.01)


def test_detections_below_min_confidence_are_ignored():
    src = source(FakeCamera(frame()), FakeDetector([PixelDetection(320, 240, 0.2)]), min_confidence=0.3)

    assert src(NADIR) == []


def test_detections_outside_the_image_are_ignored():
    src = source(FakeCamera(frame()), FakeDetector([PixelDetection(700, 240, 0.9), PixelDetection(10, -1, 0.9)]))

    assert src(NADIR) == []


def test_no_frame_gives_no_detections_and_skips_the_detector():
    det = FakeDetector([PixelDetection(320, 240, 0.9)])
    src = source(FakeCamera(None), det)

    assert src(NADIR) == [] and det.calls == 0


def test_stale_frame_is_dropped_and_counted():
    src = source(FakeCamera(frame(t=NOW - 0.5)), FakeDetector([PixelDetection(320, 240, 0.9)]), max_frame_age_s=0.3)

    out = src(NADIR)

    assert out == [] and src.stale_frames == 1 and src.frames == 0


def test_frame_of_another_size_is_refused_and_marks_the_source_unhealthy():
    src = source(FakeCamera(frame(w=1280, h=720)), FakeDetector([PixelDetection(320, 240, 0.9)]))

    out = src(NADIR)

    assert out == [] and not src.ok


@pytest.mark.parametrize("cam_ok, det_ok", [(False, True), (True, False)])
def test_source_is_unhealthy_when_camera_or_detector_is(cam_ok, det_ok):
    src = source(FakeCamera(frame(), ok=cam_ok), FakeDetector([], ok=det_ok))

    assert not src.ok


def test_stubs_produce_nothing_and_report_unhealthy():
    cam, det = StubCamera(CFG), StubDetector()

    assert (cam.ok, cam.grab(), det.ok, det.detect(frame())) == (False, None, False, [])


def test_camera_detector_setting_builds_a_safe_unhealthy_source():
    cfg = AirConfig(survey=SurveyConfig(detector="camera"))

    src = make_frame_source(cfg, LocalFrame(LatLon(-35.36, 149.16)), clock=lambda: NOW)

    assert src is not None and not src.ok and src(NADIR) == []


def test_sim_setting_builds_a_healthy_source():
    cfg = AirConfig(survey=SurveyConfig(detector="sim"))

    src = make_frame_source(cfg, LocalFrame(LatLon(-35.36, 149.16)), clock=lambda: NOW)

    assert src is not None and src.ok


def test_none_setting_builds_no_source():
    cfg = AirConfig(survey=SurveyConfig(detector="none"))

    assert make_frame_source(cfg, LocalFrame(LatLon(-35.36, 149.16)), clock=lambda: NOW) is None
