# Work on geotagging

This guide is for anyone changing how scouts find and locate people: adding a camera driver, integrating a person detector, or tuning accuracy. It covers how a detection becomes a confirmed target, where the code lives, the two stubs you replace (`StubCamera`, `StubDetector`), and how to test from unit tests to SITL.

**On the real scouts the detector is `nidar_pipeline`** (`uav/edge`, C++, TensorRT on the Jetson), selected with `survey.detector: pipeline`. It detects people on the GPU, tags each frame with the vehicle pose interpolated at the frame's capture time, and sends one datagram per frame to `rs_air` on localhost ([protocol, section 5](../reference/protocol.md#5-pipeline-datagrams-nidar_pipeline--rs_air-scout-only)). `rs_air` projects and tracks as below. How to set it up and fly it: [fly-the-scout-detector.md](fly-the-scout-detector.md).

`survey.detector: camera` is the older Python seam (a `Camera` and a `Detector` inside `rs_air`). It still has stubs only: no frames, no detections, and the health line shows "✗ detector" (UI vehicle panel; in `rsctl board`, bit `0x04` of `health` is clear). The Jetson cannot use it for the real model: JetPack 4.6's TensorRT only has Python 3.6 bindings, and `rs_air` runs on Python 3.12.

## How a detection becomes a target

```
scout companion computer                                                              GCS
 nidar_pipeline (C++): camera ─▶ TensorRT detector ─▶ pose at capture time ─▶ UDP datagram
                                                    │
 rs_air (survey role): PipelineFrameSource ─────────┤  (survey.detector: pipeline)
              or Camera.grab() ─▶ Frame ─▶ Detector.detect() ─▶ PixelDetection (u, v, conf)
                                                    │  + FC pose (position, attitude)
                                                    ▼
                                ground_fix(): pixel ray ∩ ground plane ─▶ FrameDetection (east/north, sigma, conf)
                                                    ▼
                         LocalTracker: merge frames (3 m gate), report after 2 hits
                                                    ▼
                       RS_TARGET_REPORT (re-sent every 2 s until RS_TARGET_ACK, 5 tries) ─▶ rs_core MissionDesk
                                                                                             │  board.reports
                                                                                             ▼
                                                            rs_mission: CandidateManager fuses reports from all
                                                            scouts (4 m merge radius), authorize() confirms
                                                            ─▶ target CONFIRMED ─▶ delivery dispatch
```

1. **Each survey frame** (`camera.detect_fps`, default 2 Hz): `SurveyBehaviour.step` takes the flight controller (FC) pose and calls the frame source. It does this only while armed and above `survey.min_alt_m`.
2. **Frame source** (`FrameSource`): pose in, ground detections out. Three implementations:
   - `PipelineFrameSource`: the newest `nidar_pipeline` datagram; projects with the pose **in the datagram** (capture time), not the FC pose passed in (which is 0.1-0.3 s later; at 10 m/s that is 1-3 m of error). Used on real scouts.
   - `SimFrameSource`: projects configured ground-truth people through the camera model with pose noise. Used in SITL.
   - `CameraFrameSource`: `Camera` + `Detector` + `ground_fix` in Python (stubs).
3. **Ground projection** (`ground_fix`): intersects the pixel's ray with a flat ground plane at home altitude. It gives each fix a `sigma_m` built from GNSS, attitude, altitude, timing and pixel errors (`PoseUncertainty`). Pixels further than `survey.max_off_nadir_deg` from straight down are dropped.
4. **Tracker** (`LocalTracker`): associates fixes across frames in ground coordinates. It reports a track once it has 2 hits (or 1 hit at confidence ≥ 0.85), and again whenever the track improves.
5. **Report and fusion:**
   - `rs_core` acks the report and puts it on the board.
   - `rs_mission` fuses reports from every scout and confirms a target with the `fusion` rules in `config/mission.yaml`.
   - Every refusal has a reason, shown in the UI and in `rsctl board`.

## Directory structure

| Path | What it holds | Change it when |
|---|---|---|
| `uav/edge/` | `nidar_pipeline` (C++/CUDA/TensorRT): camera source, MAVLink pose reader, GPU detector, pose interpolation, `--publish-udp`; probes, unit tests, LEAF-YOLO ONNX models, Makefile and run scripts. See [fly-the-scout-detector.md](fly-the-scout-detector.md). | Changing the detector, camera or pose timing. |
| `uav/rs_air/geotag/pipeline_source.py` | `PipelineFrameSource`: datagram parsing, attitude conversion (ENU/FLU quaternion → NED/FRD Euler), box → pixel, `ground_fix`, health. | Changing the datagram or how a box becomes a ground point. |
| `sim/fake_pipeline.py`, `sim/run_jetson_e2e.py`, `sim/jetson/` | SITL stand-in for the pipeline (same datagrams) and the Jetson SITL test. | With every datagram change. |
| `uav/rs_air/geotag/camera.py` | `Frame`, the `Camera` protocol, `StubCamera`. | **Adding a camera driver.** |
| `uav/rs_air/geotag/detector.py` | `PixelDetection`, the `Detector` protocol, `StubDetector`. | **Integrating a detector model.** |
| `uav/rs_air/geotag/camera_source.py` | `CameraFrameSource`: grab → age check → detect → confidence filter → `ground_fix`. | Changing what happens between a frame and a ground fix. |
| `uav/rs_air/geotag/survey.py` | The `FrameSource` protocol, `make_frame_source` (picks the source from `survey.detector`), and `SurveyBehaviour` (frame timing, tracker, reports and retries). | Selecting your driver and model; the reporting rules. |
| `uav/rs_air/geotag/projection.py` | `CameraModel` (pinhole, mount angles), `Pose`, `PoseUncertainty`, `ground_fix`. | Camera geometry, distortion, terrain, error model. |
| `uav/rs_air/geotag/tracker.py` | `FrameDetection`, `Track`, `LocalTracker`. | Association gate, report rules. |
| `uav/rs_air/geotag/sim_detector.py` | `SimDetector` (recall by pixel size, false positives, pose noise) and `SimFrameSource`. | Making the simulation more realistic. |
| `uav/rs_air/agent.py` | Sends reports, handles acks, sets the `DETECTOR` health bit from `FrameSource.ok`. | Rarely. |
| `uav/rs_air/__main__.py` | Builds the frame source for scouts (`make_frame_source(cfg, frame, time.monotonic)`). | Rarely. |
| `shared/py/rs_common/config.py` | `CameraConfig` and `SurveyConfig` (air.yaml); `FusionPolicy` (mission.yaml). | A new setting. Document it in the tables below. |
| `gcs/mission/rs_mission/fusion.py` | `CandidateManager` (multi-scout fusion), `authorize` (confirmation rules). | How reports become confirmed targets. |
| `tests/air/test_camera_source.py` | The camera glue and stubs, with a fake camera and detector and the real projection. | With every camera-path change. |
| `tests/air/test_perception.py`, `test_survey_and_agent.py` | Projection, tracker, survey loop, health bits. | With every geometry or tracker change. |
| `tests/mission/test_fusion.py` | Fusion and confirmation rules. | With every fusion change. |
| `sim/e2e/air.yaml`, `sim/run_e2e.py` | SITL end to end with one simulated person. | When the pipeline's behaviour changes. |

`rs_air` runs on the companion computer from the slim `air` pixi environment (Python 3.12, numpy, pydantic, pymavlink). Anything your driver or model imports must also be installed there, for `linux-aarch64` too.

## Settings (`config/air.yaml`)

All optional. The defaults are in `rs_common/config.py`.

| Key | Default | Meaning |
|---|---|---|
| `camera.width_px`, `camera.height_px` | 1920, 1080 | Frame size the driver must deliver. Frames of another size are refused, because the intrinsics depend on it. |
| `camera.hfov_deg` | 66 | Horizontal field of view; gives the focal length in pixels. |
| `camera.detect_fps` | 2 | Frames per second the survey loop processes. |
| `camera.mount_roll_deg`, `mount_pitch_deg`, `mount_yaw_deg` | 0 | Camera-to-body rotation. 0 = looking straight down, image top towards the nose. Positive pitch tilts the view forward: the scouts' oblique camera is `mount_pitch_deg: 45` (range ±80). |
| `camera.fx_px`, `fy_px`, `cx_px`, `cy_px` | unset | Calibrated intrinsics of the delivered frame. Unset: `fx = fy` from `hfov_deg`, principal point at the centre. |
| `survey.detector` | `sim` | `pipeline` (the scout's `nidar_pipeline`), `sim`, `camera` (Python Camera + Detector stubs) or `none`. |
| `survey.pipeline_listen` | `127.0.0.1:14600` | `pipeline` only: UDP address the datagrams arrive on (`nidar_pipeline --publish-udp`). |
| `survey.pipeline_classes` | `[0, 1]` | `pipeline` only: model classes that are people (LEAF-YOLO VisDrone: 0 pedestrian, 1 people). |
| `survey.contact_point` | `center` | `pipeline` only: pixel projected per box. `center` from straight down; `bottom` (bottom centre = the feet) for an oblique camera, where the box centre sits about half a body height behind the feet. |
| `survey.pipeline_max_age_s` | 1.0 | `pipeline` only: skip a frame that arrives later than this after capture. The pose is the capture-time pose, so this only limits how stale a track update may be. |
| `survey.pipeline_stale_s` | 2.0 | `pipeline` only: no datagram for this long clears the DETECTOR health bit. |
| `survey.min_alt_m` | 5 | No geotagging below this height (takeoff, landing). |
| `survey.max_off_nadir_deg` | 55 | Pixels further from straight down are not projected; their error grows quickly. |
| `survey.min_confidence` | 0.3 | `camera` and `pipeline`: detections below this are ignored. |
| `survey.max_frame_age_s` | 0.3 | `camera` only: frames older than this when grabbed are dropped, because the pose has moved on. |
| `survey.sim_targets`, `survey.sim_seed` | none, 0 | `sim` only: ground-truth people and the noise seed. |

Confirmation rules are in `config/mission.yaml` under `fusion`: `merge_radius_m`, `min_obs`, `min_obs_confident`, `conf_confident`, `conf_single`, `conf_min`, `max_sigma_m`.

## Add a camera driver

1. **Create a module**, for example `uav/rs_air/geotag/camera_v4l2.py`, with a class that has the same methods as `Camera`: `ok`, `grab()` and `close()`. Read the docstrings in `camera.py`. The rules that matter:
   - **Timestamp at capture** with `time.monotonic()`. `CameraFrameSource` drops frames older than `survey.max_frame_age_s`, and a late timestamp shows up as position error along the flight direction (`ground speed × delay`).
   - **Never block the agent loop.** Capture in a thread, keep only the newest frame, and let `grab()` return it (or None).
   - **Deliver `camera.width_px × camera.height_px`.** Resize or crop in the driver if the sensor differs, and set `hfov_deg` for the delivered image.
   - **`ok` is False** while the device is closed or erroring. It drives the DETECTOR health bit, so the operator sees a dead camera in the UI.
2. **Select it** in `make_frame_source` (`survey.py`): replace `StubCamera(cfg.camera)` in the `camera` branch. If you add a config key to choose between drivers, add it to `CameraConfig` and to the settings table above.
3. **Test it** with a unit test that feeds recorded frames, not the device. For example, check that `grab()` returns each frame once with increasing `seq`.
4. **Dependencies:** a new package (OpenCV, a vendor SDK) is a decision for the team. Ask before adding it to `pixi.toml`, and check that it installs in the `air` environment on `linux-aarch64`.

## Add a detector

1. **Create a module**, for example `uav/rs_air/geotag/detector_onnx.py`, with a class that has the same methods as `Detector`: `ok` and `detect(frame) -> list[PixelDetection]`.
   - **`u, v` is the person's ground contact point.** The box centre is fine from straight down. When looking obliquely, the bottom centre of the box is closer to where the person touches the ground.
   - **`conf` should be calibrated** (0..1). `survey.min_confidence` filters it on the drone, and `rs_mission`'s `conf_*` rules weigh it at the GCS.
   - **Slow models run in a worker.** `detect` is called at `detect_fps` on the agent loop. If inference takes longer than about `1 / detect_fps`, run it in a thread and return the latest finished result. Keep the frame's `t_capture` with it.
2. **Select it** in `make_frame_source`: replace `StubDetector()`.
3. **Test the wrapper**, not the model. Feed a known image (or a fake model output) and check the conversion to `PixelDetection`: box to `u, v`, score to `conf`, and class filtering. `tests/air/test_camera_source.py` shows the fakes.
4. **Measure the model separately**, on recorded flight images: recall at your survey altitude, and false positives per frame. Put the numbers into `DetectorModel` in `sim_detector.py`, so SITL behaves like the real model.

## Test it

| Level | Command | What it covers |
|---|---|---|
| Unit | `pixi run pytest tests/air tests/mission` | Projection, tracker, camera glue and stubs, survey loop, health bits, fusion rules |
| Lint and types | `pixi run lint` and `pixi run typecheck` | Includes `uav/rs_air` |
| Pipeline source | `pixi run pytest tests/air/test_pipeline_source.py` | Datagram parsing, the C++ attitude convention, 45 deg mount, capture-time pose, health |
| SITL end to end | `RS_ARDUPILOT=/path/to/ardupilot pixi run e2e` | Simulated detector → report → confirm → delivery (about 160 s) |
| Jetson SITL | `pixi run jetson-e2e --jetson USER@HOST --gcs-host GCS_IP [--detector real]` | Drone side on the Jetson (SITL, rs_air, `fake_pipeline` or the real `nidar_pipeline`) → GCS here; error of every confirmed person ([fly-the-scout-detector.md](fly-the-scout-detector.md#test-in-sitl-on-the-jetson)) |
| Pipeline (C++) | `make -C uav/edge test` (on the Jetson) | MAVLink parser, pose buffer, GPU kernels |
| Bench (real camera) | See below | Driver, detector and projection on the hardware |

There is no camera in SITL. `pixi run e2e` uses the simulated detector; `pixi run jetson-e2e` uses `sim/fake_pipeline.py`, which sends the pipeline's datagrams from SITL's pose, or the real `nidar_pipeline` on recorded images. Real-camera checks happen on the bench and in the field ([field-experiments.md](field-experiments.md), stage 6).

**Bench check of projection.** This catches mount angle, axis or timestamp mistakes before flight. The survey loop only runs armed and above `survey.min_alt_m`, with the FC's altitude, so on the bench call `CameraFrameSource` directly with the measured pose:

1. Fix the camera at a measured height looking straight down (for example 3 m, image top towards north).
2. Put a person or a marker at known offsets, for example 1 m east of the point under the camera.
3. Run this with your driver and detector in place of the stubs, from the repository root:

   ```bash
   PYTHONPATH=shared/py:uav pixi run -e air python -c "
   import time
   from rs_common.config import CameraConfig
   from rs_air.geotag.camera import StubCamera
   from rs_air.geotag.detector import StubDetector
   from rs_air.geotag.camera_source import CameraFrameSource
   from rs_air.geotag.projection import CameraModel, Pose, PoseUncertainty
   cfg = CameraConfig()
   src = CameraFrameSource(StubCamera(cfg), StubDetector(), CameraModel(cfg), PoseUncertainty(), time.monotonic)
   pose = Pose(e=0, n=0, alt=3.0, roll=0, pitch=0, yaw=0)
   for _ in range(10):
       print([(round(d.pos.e, 2), round(d.pos.n, 2), round(d.sigma_m, 2)) for d in src(pose)], 'ok' if src.ok else 'NOT ok')
       time.sleep(0.5)
   "
   ```

4. Each line lists the people found as (east, north, sigma) in metres from the point under the camera. Compare them with the measured offsets: the error should be within `sigma_m`. With the stubs, every line is `[] NOT ok`.

## Tune accuracy

- **`sigma_m` too large or too small?** It comes from `PoseUncertainty`. Lower `pos_m` when RTK is fitted (RTK fixed ≈ 0.05 m). Raise `time_s` if the camera timestamps are uncertain.
- **Reports split into several targets?** The tracker gate (3 m) or `fusion.merge_radius_m` (4 m) is smaller than your real scatter. Fix the error source first, usually timing or mount angle.
- **Too many false targets?** Raise `survey.min_confidence` on the drone or `fusion.min_obs` at the GCS.

## Not done yet

- **Python camera seam.** `Camera` and `Detector` are stubs; the real detector is `nidar_pipeline` (`survey.detector: pipeline`).
- **Pose at capture time** exists only on the pipeline path (the C++ pose buffer). The `camera` and `sim` sources use the current FC pose.
- **Flat-ground assumption.** People are located on a plane at home altitude. On slopes, the error grows with height difference × tan(off-nadir).
- **Lens distortion.** `CameraModel` is a pinhole with the principal point at the image centre. Calibrate and undistort pixels before `ground_fix` if the lens needs it.
