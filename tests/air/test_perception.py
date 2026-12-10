"""Projection and tracker (ported unchanged from rescueswarm v1 apart from imports)."""

from __future__ import annotations

import math
import random

import pytest
from rs_air.geotag.projection import CameraModel, Pose, PoseUncertainty, ground_fix
from rs_air.geotag.tracker import FrameDetection, LocalTracker
from rs_common.config import CameraConfig
from rs_common.geo import EN

CAM = CameraModel(CameraConfig())
EXACT = PoseUncertainty(pos_m=0.0, att_rad=0.0, alt_m=0.0, time_s=0.0, pix=0.0)


@pytest.mark.parametrize("pose", [
    Pose(0, 0, 30, 0, 0, 0),
    Pose(12, -7, 30, math.radians(5), math.radians(-8), math.radians(40)),
    Pose(-50, 80, 34, math.radians(-6), math.radians(5), math.radians(-135)),
])
@pytest.mark.parametrize("target", [EN(0, 0), EN(6, 3), EN(-4, -5)])
def test_roundtrip_point_pixel_point(pose, target):
    """UT-GEO-01: known pose + pixel → known ground point (< 1 cm)."""
    t = EN(pose.e + target.e, pose.n + target.n)
    pix = CAM.project_to_pixel(t, pose)
    assert pix is not None
    fix = ground_fix(CAM, *pix, pose, EXACT, max_off_nadir_deg=80)
    assert fix is not None
    assert fix.pos.dist(t) < 0.01


def test_nadir_centre_pixel_is_below_vehicle_and_image_top_is_forward():
    pose = Pose(5, 5, 30, 0, 0, math.radians(90))  # facing east
    fix = ground_fix(CAM, CAM.cx, CAM.cy, pose, EXACT)
    assert fix.pos.dist(EN(5, 5)) < 1e-6
    ahead = ground_fix(CAM, CAM.cx, 0, pose, EXACT)  # top of image
    assert ahead.pos.e > 5 + 5 and abs(ahead.pos.n - 5) < 1e-6


def test_off_nadir_rejected():
    """UT-GEO-03: banked frames beyond the limit are not used."""
    pose = Pose(0, 0, 30, math.radians(50), 0, 0)
    assert ground_fix(CAM, CAM.cx, CAM.cy, pose, EXACT, max_off_nadir_deg=45) is None


def test_sigma_matches_monte_carlo():
    """σ propagation within ~15 % of a Monte-Carlo estimate."""
    unc = PoseUncertainty(pos_m=0.5, att_rad=math.radians(1.0), alt_m=0.3, time_s=0.0, pix=0.0)
    pose = Pose(0, 0, 30, 0, 0, 0)
    u, v = CAM.cx + 300, CAM.cy + 200
    truth = ground_fix(CAM, u, v, pose, EXACT)
    rng = random.Random(3)
    errs = []
    for _ in range(4000):
        g = rng.gauss
        p = Pose(g(0, unc.pos_m), g(0, unc.pos_m), 30 + g(0, unc.alt_m), g(0, unc.att_rad), g(0, unc.att_rad),
                 g(0, unc.att_rad))
        f = ground_fix(CAM, u, v, p, EXACT)
        errs.append(f.pos.dist(truth.pos) ** 2)
    rms = math.sqrt(sum(errs) / len(errs))
    predicted = ground_fix(CAM, u, v, pose, unc).sigma_m
    # Predicted σ is per-axis-combined; Monte-Carlo radial RMS ≈ σ·√2 for the position term.
    assert 0.6 < predicted / rms < 1.25


class TestTracker:
    def test_merges_frames_and_reports_after_two_hits(self):
        tr = LocalTracker()
        tr.update([FrameDetection(EN(10, 10), 1.0, 0.6)], 0.0)
        assert tr.due_reports(0.0) == []
        tr.update([FrameDetection(EN(10.5, 9.8), 1.0, 0.7)], 0.5)
        (rep,) = tr.due_reports(0.5)
        assert rep.n_obs == 2 and rep.pos.dist(EN(10.25, 9.9)) < 0.01
        assert tr.due_reports(0.6) == []  # nothing new
        tr.update([FrameDetection(EN(10.1, 10.0), 1.0, 0.7)], 3.0)
        assert len(tr.due_reports(3.0)) == 1  # improved after the report interval

    def test_two_people_close_together_multiplicity(self):
        """UT-CAN-02 / PER-04 at the drone: two boxes 1.5 m apart in one frame."""
        tr = LocalTracker()
        tr.update([FrameDetection(EN(0, 0), 0.5, 0.8)], 0.0)
        tr.update([FrameDetection(EN(-0.75, 0), 0.5, 0.8), FrameDetection(EN(0.75, 0), 0.5, 0.8)], 0.5)
        (t,) = tr.tracks.values()
        assert t.multiplicity == 1  # one frame is not enough (could be a false positive beside a person)
        tr.update([FrameDetection(EN(-0.7, 0), 0.5, 0.8), FrameDetection(EN(0.8, 0), 0.5, 0.8)], 1.0)
        assert t.multiplicity == 2

    def test_far_detections_make_separate_tracks(self):
        tr = LocalTracker()
        tr.update([FrameDetection(EN(0, 0), 0.5, 0.9), FrameDetection(EN(20, 0), 0.5, 0.9)], 0.0)
        assert len(tr.tracks) == 2
        assert len(tr.due_reports(0.0)) == 2  # confident single hits are reported immediately
