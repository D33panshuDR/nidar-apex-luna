"""Pixel → ground geo-projection with uncertainty.

Frames (all right-handed):

* local NED: north, east, down; ground plane at down = 0 (flat field, home level)
* body: x forward, y right, z down (ArduPilot convention)
* camera: x = image right (u), y = image down (v), z = optical axis

At zero mount angles the camera looks straight down with the image top towards
the nose: camera x → body +y, camera y → body −x, camera z → body +z.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from rs_common.config import CameraConfig
from rs_common.geo import EN

R_NOMINAL_BC = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Body→NED rotation from Euler angles in radians (ZYX, aerospace)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


@dataclass(frozen=True)
class Pose:
    """Vehicle pose in the local frame. ``alt`` is height above the ground plane."""

    e: float
    n: float
    alt: float
    roll: float   # rad
    pitch: float  # rad
    yaw: float    # rad, 0 = north, clockwise positive
    gs: float = 0.0

    @property
    def ned(self) -> np.ndarray:
        return np.array([self.n, self.e, -self.alt])


class CameraModel:
    def __init__(self, cfg: CameraConfig) -> None:
        self.cfg = cfg
        self.fx = cfg.fx_px if cfg.fx_px is not None else cfg.fx
        self.fy = cfg.fy_px if cfg.fy_px is not None else self.fx
        self.cx = cfg.cx_px if cfg.cx_px is not None else cfg.width_px / 2
        self.cy = cfg.cy_px if cfg.cy_px is not None else cfg.height_px / 2
        r_mount = rot_zyx(math.radians(cfg.mount_roll_deg), math.radians(cfg.mount_pitch_deg),
                          math.radians(cfg.mount_yaw_deg))
        self.R_bc = r_mount @ R_NOMINAL_BC

    def ray_ned(self, u: float, v: float, pose: Pose) -> np.ndarray:
        r_c = np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        r = rot_zyx(pose.roll, pose.pitch, pose.yaw) @ self.R_bc @ r_c
        return r / np.linalg.norm(r)

    def project_to_pixel(self, point: EN, pose: Pose, ground_alt: float = 0.0) -> tuple[float, float] | None:
        """Ground point → pixel (None if behind the camera or outside the image)."""
        p = np.array([point.n, point.e, -ground_alt]) - pose.ned
        R = rot_zyx(pose.roll, pose.pitch, pose.yaw) @ self.R_bc
        c = R.T @ p
        if c[2] <= 0.1:
            return None
        u = self.fx * c[0] / c[2] + self.cx
        v = self.fy * c[1] / c[2] + self.cy
        if 0 <= u < self.cfg.width_px and 0 <= v < self.cfg.height_px:
            return float(u), float(v)
        return None

    def pixels_per_metre(self, range_m: float) -> float:
        return self.fx / max(range_m, 0.1)


@dataclass(frozen=True)
class GroundFix:
    pos: EN
    sigma_m: float
    off_nadir_deg: float
    range_m: float


@dataclass(frozen=True)
class PoseUncertainty:
    pos_m: float = 1.5        # GNSS horizontal σ (RTK fixed ≈ 0.05, float ≈ 0.5, 3D ≈ 1.5)
    att_rad: float = math.radians(1.0)
    alt_m: float = 0.3
    time_s: float = 0.005
    pix: float = 2.0


def ground_fix(cam: CameraModel, u: float, v: float, pose: Pose, unc: PoseUncertainty,
               max_off_nadir_deg: float = 55.0, ground_alt: float = 0.0) -> GroundFix | None:
    """Intersect the pixel ray with the ground plane; None if unusable."""
    r = cam.ray_ned(u, v, pose)
    if r[2] <= 1e-6:
        return None
    off = math.degrees(math.acos(min(1.0, r[2])))
    if off > max_off_nadir_deg:
        return None
    p = pose.ned
    s = (-ground_alt - p[2]) / r[2]
    if s <= 0:
        return None
    x = p + s * r
    h = pose.alt - ground_alt
    th = math.radians(off)
    sigma2 = (unc.pos_m ** 2
              + (h * unc.att_rad / math.cos(th) ** 2) ** 2
              + (math.tan(th) * unc.alt_m) ** 2
              + (pose.gs * unc.time_s) ** 2
              + (h * unc.pix / cam.fx / math.cos(th) ** 2) ** 2)
    return GroundFix(pos=EN(float(x[1]), float(x[0])), sigma_m=math.sqrt(sigma2), off_nadir_deg=off,
                     range_m=float(s))
