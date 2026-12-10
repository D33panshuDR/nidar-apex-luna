"""Simulated camera + detector for SITL/in-process simulation.

Ground-truth survivors are projected into the image with the *true* pose; the
pixel is then geo-projected with a *noisy* pose estimate, exactly as the real
pipeline would. Recall depends on how many pixels a person covers; false
positives appear at random places and do not repeat across frames.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from rs_common.geo import EN

from .projection import CameraModel, Pose, PoseUncertainty, ground_fix
from .tracker import FrameDetection

PERSON_SIZE_M = 0.45


@dataclass(frozen=True)
class DetectorModel:
    recall_max: float = 0.95
    px_zero: float = 8.0      # recall 0 below this many pixels across a person
    px_full: float = 16.0     # recall_max above this
    fp_per_frame: float = 0.05
    pix_noise: float = 2.0
    conf_mean: float = 0.75


@dataclass
class SimTarget:
    pos: EN
    visible: bool = True


class SimDetector:
    def __init__(self, cam: CameraModel, model: DetectorModel, unc: PoseUncertainty, seed: int = 0,
                 max_off_nadir_deg: float = 55.0) -> None:
        self.cam = cam
        self.model = model
        self.unc = unc
        self.rng = random.Random(seed)
        self.max_off_nadir = max_off_nadir_deg
        self.frames = 0
        self.true_hits = 0
        self.false_hits = 0

    def _recall(self, px: float) -> float:
        m = self.model
        if px <= m.px_zero:
            return 0.0
        return m.recall_max * min(1.0, (px - m.px_zero) / (m.px_full - m.px_zero))

    def _noisy_pose(self, true: Pose) -> Pose:
        u = self.unc
        g = self.rng.gauss
        return Pose(true.e + g(0, u.pos_m), true.n + g(0, u.pos_m), true.alt + g(0, u.alt_m),
                    true.roll + g(0, u.att_rad), true.pitch + g(0, u.att_rad), true.yaw + g(0, u.att_rad),
                    true.gs)

    def frame(self, true_pose: Pose, targets: list[SimTarget]) -> list[FrameDetection]:
        self.frames += 1
        est = self._noisy_pose(true_pose)
        dets: list[FrameDetection] = []
        for tgt in targets:
            if not tgt.visible:
                continue
            pix = self.cam.project_to_pixel(tgt.pos, true_pose)
            if pix is None:
                continue
            rng_m = math.dist((tgt.pos.e, tgt.pos.n, 0.0), (true_pose.e, true_pose.n, true_pose.alt))
            px = PERSON_SIZE_M * self.cam.pixels_per_metre(rng_m)
            if self.rng.random() > self._recall(px):
                continue
            u = pix[0] + self.rng.gauss(0, self.model.pix_noise)
            v = pix[1] + self.rng.gauss(0, self.model.pix_noise)
            fix = ground_fix(self.cam, u, v, est, self.unc, self.max_off_nadir)
            if fix is None:
                continue
            conf = max(0.05, min(0.99, self.rng.gauss(self.model.conf_mean, 0.1)))
            dets.append(FrameDetection(fix.pos, fix.sigma_m, conf))
            self.true_hits += 1
        n_fp = 1 if self.rng.random() < self.model.fp_per_frame else 0
        for _ in range(n_fp):
            u = self.rng.uniform(0, self.cam.cfg.width_px)
            v = self.rng.uniform(0, self.cam.cfg.height_px)
            fix = ground_fix(self.cam, u, v, est, self.unc, self.max_off_nadir)
            if fix is not None:
                dets.append(FrameDetection(fix.pos, fix.sigma_m, self.rng.uniform(0.3, 0.6)))
                self.false_hits += 1
        return dets


class SimFrameSource:
    """:class:`SimDetector` over fixed ground-truth targets, as a survey ``FrameSource`` (always healthy)."""

    def __init__(self, det: SimDetector, targets: list[SimTarget]) -> None:
        self.det = det
        self.targets = targets

    @property
    def ok(self) -> bool:
        return True

    def __call__(self, pose: Pose) -> list[FrameDetection]:
        return self.det.frame(pose, self.targets)
