# Architecture (developer reference)

The system design is in [explanation/architecture.md](explanation/architecture.md), and the wire formats are in [reference/protocol.md](reference/protocol.md). This page covers the scout detection integration: its components, data flow, key modules, and how to extend and test it.

## Components (scout)

| Component | Path | Language | Job |
|---|---|---|---|
| `nidar_pipeline` | `uav/edge/src/pipeline/` | C++17, CUDA 10.2, TensorRT 8.2 | Camera (GStreamer) → GPU letterbox → TensorRT LEAF-YOLO → candidate decode → NMS → pose lookup at capture time → per-frame UDP datagram (`--publish-udp`), JSONL, previews, summary. |
| MAVLink pose reader | `uav/edge/src/pipeline/mavlink_source.{h,cpp}` | C++ | Dependency-free MAVLink 2 parser. Serial/USB, `tcp:HOST:PORT` or `udpin:HOST:PORT`. Requests ATTITUDE_QUATERNION 50 Hz, LOCAL_POSITION_NED 20 Hz, GLOBAL_POSITION_INT 10 Hz, GPS_RAW_INT 2 Hz. Maps FCU boot time to host time and fills `PoseSources`. |
| Pose buffer | `uav/edge/src/pipeline/pose_buffer.h` | C++ | Time-ordered history; lerp position, slerp attitude at any time; status ok/too_old/not_yet/gap/empty. |
| `PipelineFrameSource` | `uav/rs_air/geotag/pipeline_source.py` | Python 3.12 | Receives the datagrams; converts the pose (lat/lon → local EN; quaternion FLU-in-ENU → NED/FRD Euler); box → pixel (`contact_point`); `ground_fix`; health. |
| Projection, tracker, reports | `uav/rs_air/geotag/{projection,tracker,survey}.py` | Python | Existing `rs_air` code: pixel ray ∩ ground plane with sigma, multi-frame tracker, `RS_TARGET_REPORT` with retries. |
| SITL stand-in | `sim/fake_pipeline.py` | Python | Same datagrams from SITL pose and simulated people. |
| Jetson SITL test | `sim/run_jetson_e2e.py`, `sim/jetson/` | Python, bash | GCS on the laptop, drone side on the Jetson over ssh. |

## Survey pipeline switch (GCS Start/Stop)

```
UI / rsctl ─gRPC SetModule─▶ rs_core MissionDesk ─RS_MODULE_COMMAND (1 Hz until confirmed)─▶ rs_air Agent ─▶ PipelineSupervisor ─spawns─▶ run_live.sh → nidar_pipeline
                                      ▲                                                         │                (own session, dies with rs_air)
                                      └──────────── RS_MODULE_STATUS.state (bit0 ON, bit1 RUNNING) ◀───────────┘
```

- `gcs/core/libs/app/src/mission_desk.cpp` (`set_survey`, `tick`, `on_module_status`): the want per scout, re-sent without limit until the status matches, never re-asserted after confirmation, a warning event when the drone changes on its own.
- `uav/rs_air/geotag/pipeline_supervisor.py`: the process (graceful stop, restart with back-off, `PR_SET_PDEATHSIG`); `wanted` is in memory only.
- `uav/rs_air/agent.py`: handles `RS_MODULE_COMMAND`, reports the survey state.
- `uav/rs_air/geotag/survey.py`: reports are held until acknowledged and re-sent only while the GCS is heard.
- `uav/edge/src/pipeline/camera_source.cpp`: the video leaves through an appsink and our own UDP socket, so no network error reaches the camera.
- Robustness rules: the supervisor restarts a pipeline that runs but sends no frame for 45 s (`alive` from `PipelineFrameSource`); `survey.py` seeds `report_seq` randomly per run (the core dedupes on scout + seq) and asks a `paced` source on every tick; `fusion.py` retires a reused (scout, track_id) instead of moving its target; `__main__.py` survives a failing tick (exit after 100 in a row); `pose_buffer.h` restarts its history on a backward clock step.
- Tests: `MissionDeskTest.*Survey*` (C++), `tests/air/test_pipeline_supervisor.py`, `ApiTest.SetModule*`, `tests/test_rsctl.py`.

## Data flow

```
camera ──(sensor time)──▶ Frame ─▶ GPU workers ─▶ post: NMS → GeoTagStage(lookup pose @ t_capture) → FrameMessage → UDP
Pixhawk ─USB─▶ MavlinkSource ─▶ PoseSources (local: attitude+ENU pos; global: lat/lon/alt/rel_alt) ──┘
UDP ─▶ PipelineFrameSource (every frame, asked on every tick) ─▶ Pose(lat/lon→EN, rel_alt, roll/pitch/yaw)
    ─▶ ground_fix per person box ─▶ LocalTracker ─▶ RS_TARGET_REPORT ─▶ rs_core ─▶ rs_mission fusion
```

Timing: `SurveyBehaviour.step` passes the FC's latest pose. `PipelineFrameSource` uses only its ground speed (for the sigma timing term). The position and attitude come from the datagram: the pose at the frame's capture time.

Frames: `rs_air` uses NED world / FRD body (`rot_zyx`). The pipeline sends FLU-in-ENU (the MAVROS convention, from `NedFrdToEnuFlu`). `euler_from_q_enu_flu` computes R_ned_frd = T · R_enu_flu · D, with T the ENU↔NED axis swap and D = diag(1, −1, −1). The test `test_attitude_from_the_pipeline_quaternion_matches_the_fc_euler_angles` re-implements the C++ formula and checks the round trip.

Camera mount: `CameraModel.R_bc = rot_zyx(mount) · R_NOMINAL_BC`. `mount_pitch_deg = +45`: optical axis forward-down, image-down backward-down (tested).

## Extend

- **A new field in the datagram:** add it in `FrameMessage` (C++), `parse_message` and `PipelineFrame` (Python) and `sim/fake_pipeline.py`. Document it in protocol.md section 5 and test it in `tests/air/test_pipeline_source.py`. Keep `v` at 1 for additive fields; bump it for breaking ones.
- **Ground-point rule** (`contact_point`): `PipelineFrameSource.__call__`.
- **Terrain or lens distortion:** `projection.py` (`ground_fix`, `CameraModel`); every source benefits.
- **Another model:** an ONNX in `uav/edge/models/<WxH>/`, an engine via `make -C uav/edge engine ENGINE=<model>-<WxH>`, and its person classes in `survey.pipeline_classes`.

## Test

| Level | Where | Command |
|---|---|---|
| Python unit | laptop | `pixi run pytest tests/air tests/mission tests/common` |
| C++ unit (parser, pose buffer) | laptop or Jetson | `cmake -S uav/edge -B <dir> && make -C <dir> test_mavlink test_pose_buffer` |
| C++ unit incl. GPU kernels | Jetson | `make -C uav/edge test` |
| SITL, drone side on the Jetson | laptop + Jetson | `pixi run jetson-e2e --jetson ... --gcs-host ... [--detector real] [--deliveries N]` |
| Lint / types | laptop | `pixi run lint`, `pixi run typecheck` |
