"""Configuration models for the Python side (rs_air on the UAV, rs_mission on the GCS).

Files and owners:

* ``config/fleet.yaml``  - shared with rs_core (C++). Python reads the fields it needs and ignores the rest.
* ``config/policy.yaml`` - shared with rs_core. Python reads only the geofence.
* ``config/mission.yaml`` - Python only: target fusion, drop authorisation and dispatch policy.
* ``config/air.yaml``     - Python only: rs_air defaults (camera, survey, delivery, payload).

Every model is frozen; Python-owned files reject unknown keys so a typo fails at load time.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator

from .geo import LatLon


class ConfigError(Exception):
    """A configuration file is missing, unreadable or invalid."""


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class _Lenient(BaseModel):
    model_config = ConfigDict(extra="ignore", frozen=True)


# ---------------------------------------------------------------- fleet.yaml (shared with rs_core)
class GeoPoint(_Lenient):
    lat: float = Field(ge=-90, le=90)
    lon: float = Field(ge=-180, le=180)

    def latlon(self) -> LatLon:
        return LatLon(self.lat, self.lon)


class Origin(GeoPoint):
    alt_amsl_m: float = 0.0


class KitSlot(_Lenient):
    slot: int = Field(ge=0, le=7)
    servo_channel: int = Field(ge=1, le=16)
    release_pwm: int = Field(1900, ge=800, le=2200)
    locked_pwm: int = Field(1100, ge=800, le=2200)


class GcsIds(_Lenient):
    sysid: int = Field(255, ge=1, le=255)


Role = Literal["scout", "delivery"]


class FleetVehicle(_Lenient):
    callsign: str = Field(min_length=1, max_length=16)
    sysid: int = Field(ge=1, le=254)
    role: Role
    udp_port: int = Field(ge=1024, le=65535)
    band_m: float = Field(gt=0, le=120)
    pad_cell: tuple[int, int] = (1, 1)
    kits: tuple[KitSlot, ...] = ()


class Fleet(_Lenient):
    mission_origin: Origin
    gcs: GcsIds = GcsIds()
    vehicles: tuple[FleetVehicle, ...]

    def by_callsign(self, callsign: str) -> FleetVehicle:
        """Return the vehicle with this callsign (case-insensitive).

        Raises:
            ConfigError: no vehicle has that callsign.
        """
        for v in self.vehicles:
            if v.callsign.upper() == callsign.upper():
                return v
        raise ConfigError(f"no vehicle {callsign!r} in fleet.yaml")


# ---------------------------------------------------------------- policy.yaml (shared): geofence only
class Geofence(_Lenient):
    max_alt_m: float = 60.0
    polygon: tuple[GeoPoint, ...] = Field(min_length=3)


class Policy(_Lenient):
    geofence: Geofence


# ---------------------------------------------------------------- mission.yaml (rs_mission)
class FusionPolicy(_Strict):
    """Target fusion and confirmation (ported from v1 DropPolicy)."""

    merge_radius_m: float = Field(4.0, gt=0.5, le=15)
    min_obs: int = Field(3, ge=1, le=20)
    min_obs_confident: int = Field(2, ge=1, le=20)
    conf_confident: float = Field(0.65, gt=0, le=1)
    conf_single: float = Field(0.85, gt=0, le=1)
    conf_min: float = Field(0.35, ge=0, le=1)
    max_sigma_m: float = Field(3.0, gt=0.1, le=20)
    drop_margin_m: float = Field(3.0, ge=0, le=20)


class DispatchPolicy(_Strict):
    auto: bool = False                 # start in manual mode; the operator flips it in the UI
    offset_m: float = Field(2.5, ge=0, le=10)   # drop this far from the person (towards the pad)
    drop_alt_m: float = Field(5.0, ge=2, le=30)
    expiry_s: int = Field(300, ge=0, le=1800)
    min_battery_pct: float = Field(40.0, ge=0, le=100)


class MissionConfig(_Strict):
    fusion: FusionPolicy = FusionPolicy()
    dispatch: DispatchPolicy = DispatchPolicy()


# ---------------------------------------------------------------- air.yaml (rs_air)
class CameraConfig(_Strict):
    width_px: int = Field(1920, ge=320, le=8192)
    height_px: int = Field(1080, ge=240, le=8192)
    hfov_deg: float = Field(66.0, gt=10.0, lt=150.0)
    detect_fps: float = Field(2.0, gt=0.1, le=60.0)
    # Camera-to-body rotation (deg): camera looks along body +z (down) at zero. Positive pitch tilts the view
    # forward: the scouts' oblique camera is mount_pitch_deg: 45.
    mount_roll_deg: float = Field(0.0, ge=-30, le=30)
    mount_pitch_deg: float = Field(0.0, ge=-80, le=80)
    mount_yaw_deg: float = Field(0.0, ge=-180, le=180)
    # Calibrated intrinsics in pixels of the delivered frame (GEO-06). Unset: fx = fy from hfov_deg and the
    # principal point at the image centre.
    fx_px: float | None = Field(None, gt=0)
    fy_px: float | None = Field(None, gt=0)
    cx_px: float | None = Field(None, ge=0)
    cy_px: float | None = Field(None, ge=0)

    @property
    def fx(self) -> float:
        return (self.width_px / 2) / math.tan(math.radians(self.hfov_deg) / 2)


class SimTarget(_Strict):
    lat: float = Field(ge=-90, le=90)
    lon: float = Field(ge=-180, le=180)


class SurveyConfig(_Strict):
    # sim = simulated detector (SITL); pipeline = the scout's nidar_pipeline (uav/edge) over local UDP;
    # camera = Camera + Detector in Python (stubs); none = no geotagging.
    detector: Literal["sim", "pipeline", "camera", "none"] = "sim"
    sim_targets: tuple[SimTarget, ...] = ()
    sim_seed: int = 0
    max_off_nadir_deg: float = Field(55.0, gt=5, le=80)
    min_alt_m: float = Field(5.0, ge=0, le=100)   # do not geotag below this height (takeoff/landing)
    min_confidence: float = Field(0.3, ge=0, le=1)     # camera: ignore weaker detections
    max_frame_age_s: float = Field(0.3, gt=0, le=5)    # camera: drop frames older than this (pose has moved on)
    # pipeline: nidar_pipeline datagrams (docs/reference/protocol.md section 5)
    pipeline_listen: str = Field("127.0.0.1:14600", pattern=r"^[A-Za-z0-9.\-]+:[0-9]{1,5}$")
    pipeline_classes: tuple[int, ...] = (0, 1)          # model classes that are people (LEAF-YOLO VisDrone: 0, 1)
    contact_point: Literal["center", "bottom"] = "center"  # pixel projected: box centre, or bottom centre (feet)
    pipeline_max_age_s: float = Field(1.0, gt=0, le=10)  # skip frames whose result arrives later than this
    pipeline_stale_s: float = Field(2.0, gt=0, le=30)    # no datagram for this long: detector health bit clear
    # pipeline: let rs_air start and stop the pipeline when the operator presses Start/Stop in the GCS (RS_MODULE_COMMAND).
    # False = the pipeline is started by hand (uav/edge/run_scout.sh) and the GCS button has no effect.
    supervise_pipeline: bool = False
    pipeline_engine: str = "leaf-s-640x384"
    pipeline_args: tuple[str, ...] = ()                  # extra nidar_pipeline options, mainly the camera (--cam-width ...)
    pipeline_mavlink: str = "auto"                       # the pipeline's own Pixhawk link: auto, a device path, tcp:HOST:PORT
    pipeline_stream: bool = True                         # send reference video to the GCS Streams tab (port 5600 + sysid)
    pipeline_stream_opts: tuple[str, ...] = ()           # e.g. ("--stream-size", "320x180", "--stream-fps", "5")


class DeliveryConfig(_Strict):
    arrive_tol_m: float = Field(1.5, gt=0.1, le=10)
    alt_tol_m: float = Field(0.7, gt=0.1, le=5)
    settle_s: float = Field(2.0, ge=0, le=20)
    max_speed_mps: float = Field(0.5, gt=0, le=5)
    release_confirm_s: float = Field(1.0, gt=0, le=10)
    post_release_s: float = Field(1.0, ge=0, le=10)
    step_timeout_s: float = Field(120.0, gt=5, le=900)   # takeoff / transit / descend each
    min_gps_fix: int = Field(3, ge=0, le=6)              # 3 = 3D fix; set 5/6 when RTK is fitted
    # Hardware seams (docs/how-to/work-on-delivery.md); "stub" = placeholder that fails closed.
    kit_sensors: Literal["none", "stub"] = "none"        # none = open loop (no presence sensors)
    release: Literal["servo", "stub"] = "servo"           # servo = FC servo output per slot (fleet.yaml kits)
    drop_zone_check: Literal["none", "stub"] = "none"    # none = always clear


class StreamConfig(_Strict):
    """Live video to the GCS (docs/how-to/work-on-streaming.md). H.264 in MPEG-TS over UDP, sent by ffmpeg."""

    enabled: bool = False
    source: Literal["test", "file", "v4l2", "rpicam"] = "test"   # test = generated pattern, no camera needed
    file: str = ""                     # source=file: video played in a loop
    device: str = "/dev/video0"        # source=v4l2: USB camera
    width_px: int = Field(640, ge=160, le=1920, multiple_of=2)
    height_px: int = Field(360, ge=120, le=1080, multiple_of=2)
    fps: int = Field(15, ge=1, le=30)
    bitrate_kbps: int = Field(500, ge=100, le=8000)
    encoder: Literal["libx264", "h264_v4l2m2m"] = "libx264"     # h264_v4l2m2m = Pi 4 hardware encoder
    host: str = Field("", pattern=r"^[A-Za-z0-9.\-:]*$")      # GCS address; empty = host of --gcs
    base_port: int = Field(5600, ge=1024, le=65000)            # sends to base_port + sysid

    @model_validator(mode="after")
    def _file_needs_path(self) -> StreamConfig:
        if self.source == "file" and not self.file:
            raise ValueError("stream.source 'file' needs stream.file")
        return self


class AirConfig(_Strict):
    camera: CameraConfig = CameraConfig()
    survey: SurveyConfig = SurveyConfig()
    delivery: DeliveryConfig = DeliveryConfig()
    stream: StreamConfig = StreamConfig()
    tick_hz: float = Field(20.0, gt=1, le=100)
    status_hz: float = Field(1.0, gt=0.1, le=10)


# ---------------------------------------------------------------- loaders
def _read_yaml(path: Path) -> object:
    try:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except OSError as err:
        raise ConfigError(f"cannot read {path}: {err}") from err
    except yaml.YAMLError as err:
        raise ConfigError(f"{path} is not valid YAML: {err}") from err


def _load[M: BaseModel](model: type[M], path: Path, optional: bool = False) -> M:
    if optional and not path.exists():
        return model()
    data = _read_yaml(path)
    try:
        return model.model_validate(data or {})
    except ValidationError as err:
        raise ConfigError(f"{path}: {err}") from err


def load_fleet(config_dir: Path) -> Fleet:
    """Load ``fleet.yaml``.

    Raises:
        ConfigError: the file is missing or invalid.
    """
    return _load(Fleet, config_dir / "fleet.yaml")


def load_policy(config_dir: Path) -> Policy:
    """Load the parts of ``policy.yaml`` the Python side uses (geofence)."""
    return _load(Policy, config_dir / "policy.yaml")


def load_mission(config_dir: Path) -> MissionConfig:
    """Load ``mission.yaml``; all defaults if the file does not exist."""
    return _load(MissionConfig, config_dir / "mission.yaml", optional=True)


def load_air(config_dir: Path) -> AirConfig:
    """Load ``air.yaml``; all defaults if the file does not exist."""
    return _load(AirConfig, config_dir / "air.yaml", optional=True)
