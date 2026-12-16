# Fly the scout detector (Jetson)

This guide is for the team member who sets up a scout drone's Jetson, tests it in SITL and flies it. It covers deployment, wiring, configuration, the SITL test on the Jetson, the flight procedure and troubleshooting. How detections become targets: [work-on-geotagging.md](work-on-geotagging.md). The message between the two programs: [protocol, section 5](../reference/protocol.md#5-pipeline-datagrams-nidar_pipeline--rs_air-scout-only).

## What runs on the scout

```
 Pixhawk ──USB──────────▶ nidar_pipeline (C++, uav/edge)
                           camera ─▶ TensorRT LEAF-YOLO ─▶ pose at capture time ─▶ UDP 127.0.0.1:14600
                                                                                     │
 Pixhawk ──TELEM2 UART──▶ rs_air (Python 3.12, survey role) ◀────────────────────────┘
                           PipelineFrameSource ─▶ ground_fix ─▶ LocalTracker ─▶ RS_TARGET_REPORT ──Wi-Fi──▶ GCS
```

- **`nidar_pipeline`** owns the camera and its own MAVLink link to the Pixhawk. It stamps every frame with the camera sensor time and looks up the attitude and position at that time (50 Hz attitude, interpolated). Throughput on a Jetson Nano: 11.4 fps with `leaf-s-640x384` (mAP@0.5 0.487).
- **`rs_air`** projects each person to the ground with the pose of the frame it came from, tracks people over frames, and reports tracks to the GCS. It also bridges the Pixhawk to the GCS (bridge mode) unless mavlink-router does it.
- Two Pixhawk links on purpose: ArduPilot sets message rates per port, so the pipeline's 50 Hz attitude stream and the GCS telemetry do not interfere, and neither process can block the other.

## Hardware and software

| Item | Tested with |
|---|---|
| Companion computer | Jetson Nano 4 GB, JetPack 4.6.1 (L4T R32.7.1, CUDA 10.2, TensorRT 8.2.1, glibc 2.27) |
| Flight controller | Pixhawk 6C, ArduCopter; USB to the Jetson (pipeline) |
| Camera | Arducam AR0234 global-shutter MIPI camera on CSI, 1920x1200 at 30 fps (nominal 3.6 mm M12 lens, 90° horizontal). **Its driver on JetPack 4.6.1 is not confirmed** (see "Before the first flight"). A USB camera works for bench tests (`CAM_ARGS`). |
| GCS link | Wi-Fi (the mesh), static IPs |

No sudo is needed on the Jetson: pixi installs into `~/.pixi`, and everything else builds in the repository.

## Set up a Jetson

From the GCS laptop, with the repository checked out:

```bash
tools/deploy_jetson.sh <user>@<jetson-ip> [--key <ssh-key>]
```

This copies the working tree to `~/nidar-apex-luna` on the Jetson and runs `uav/edge/setup_jetson.sh` there. Or, on the Jetson itself after a `git clone`:

```bash
uav/edge/setup_jetson.sh
```

The setup:

1. installs pixi in `~/.pixi/bin` if missing;
2. installs the `air` environment (Python 3.12, numpy, pydantic, pymavlink) and generates the MAVLink dialect;
3. builds `nidar_pipeline`, its probes and tests (`make -C uav/edge build`) and runs the tests;
4. builds the TensorRT engine `leaf-s-640x384` (about 15 minutes; `--engines "leaf-s-640x384 leaf-n-512x288"` for more). Engines are specific to the device and TensorRT version: never copy them from another Jetson.

## Wire it

1. **Pixhawk USB → Jetson USB.** The pipeline's pose link. The default device is the Pixhawk 6C's `/dev/serial/by-id/...` path; set `MAV_DEV=/dev/ttyACM0` for another board.
2. **Pixhawk TELEM2 → Jetson UART** (`/dev/ttyTHS1`, pins 8/10; 3.3 V levels). On the Pixhawk: `SERIAL2_PROTOCOL 2`, `SERIAL2_BAUD 921`. This is `rs_air`'s link.
3. **Camera** on CSI (the AR0234) or USB (`/dev/video0`, bench tests).
4. The Jetson user must be in the `dialout` group for the serial ports (`groups`; an admin adds it once with `sudo usermod -aG dialout <user>`).

## Configure

`config/scout/air.yaml` is the scout's `rs_air` configuration (`run_scout.sh` uses it). Check before each campaign:

| Key | Set to |
|---|---|
| `camera.width_px`, `height_px` | The frame size the pipeline delivers (`CAM_ARGS`, default 1920x1200). A mismatch clears the DETECTOR bit and logs "frame size does not match". |
| `camera.fx_px`, `fy_px`, `cx_px`, `cy_px` | Calibrated intrinsics of that frame size (ChArUco). Until then `hfov_deg` is used. |
| `camera.mount_pitch_deg` | 45 for the oblique scout camera (positive = looking forward); measure the real mount. |
| `survey.contact_point` | `bottom` for the oblique camera (projects the feet). |
| `survey.max_off_nadir_deg` | 70 for the 45 deg camera (its top edge is about 62 deg off nadir). |

`config/fleet.yaml` gives the scout's sysid and GCS UDP port (S1: sysid 1, port 14551).

## Video to the GCS (Streams tab)

The pipeline streams the camera to the GCS as reference video, not for detection. It is H.264 in MPEG-TS over UDP, sent from a branch of the camera pipeline that takes at most two camera buffers, so a slow network can never slow the detector. It goes to the GCS port `5600 + sysid` (the Streams tab listens there). `run_scout.sh` sends it to the host you give with `--gcs` automatically; `STREAM=off` turns it off.

Measured on a Jetson Nano with a USB webcam (receiver side, over Wi-Fi/LAN):

| Setting | On the wire |
|---|---|
| **320x180, 5 fps, 40 kbit/s target (default)** | **70 kbit/s** |
| 640x360, 10 fps, 150 kbit/s target | 195-200 kbit/s |
| the old `rs_air` ffmpeg default (640x360, 15 fps, 500 kbit/s) | about 500 kbit/s |

Change it with `STREAM_OPTS="--stream-size 640x360 --stream-fps 10 --stream-kbps 150"`. Two scouts at the default use about 0.14 Mbit/s. The camera has one owner: with the pipeline running, leave `stream.enabled` off in `air.yaml`, or `rs_air`'s own ffmpeg stream would fight the pipeline for the camera. The branch needs a CSI or MJPG camera (not `--cam-format yuyv`).

Lessons from building it (GStreamer 1.14, JetPack 4.6): `videorate` only negotiates on GPU-memory frames straight from the source, so the stream branch splits off before the detector's colour conversion; and the detector and recording branches are unchanged.

## Test in SITL on the Jetson

This runs the drone side (ArduCopter SITL, `rs_air` for each drone, and the scout detector) on the Jetson, and the GCS (`rs_core`, `rs_mission`) on the laptop. It is the closest test to a flight without flying.

One-time on the Jetson: ArduCopter SITL in `~/sitl/ardupilot`. JetPack 4.6 has no pip, and its gcc 7.5 cannot compile ArduPilot 4.5, so the build takes the Python tools and GCC 12 (with a glibc 2.17 sysroot) from a pixi manifest. The script is in the [user manual](../USER_MANUAL.md#build-arducopter-sitl-on-the-jetson). It takes about 40 minutes.

On the laptop (`pixi run build` first):

```bash
pixi run jetson-e2e --jetson <user>@<jetson-ip> --gcs-host <laptop-ip>                 # simulated detector
pixi run jetson-e2e --jetson <user>@<jetson-ip> --gcs-host <laptop-ip> --deliveries 3  # choose the number of delivery drones (default 2)
pixi run jetson-e2e --jetson <user>@<jetson-ip> --gcs-host <laptop-ip> --detector real --images frames-1920x1200
```

- **`--detector fake`** (default): `sim/fake_pipeline.py` plays the detector. It reads SITL's pose on the scout's second serial port, projects the four people of `sim/jetson/air.yaml`, adds pixel noise, misses and false positives, and sends the frames 0.2 s late, like the real detector. The scout flies an alternating lawnmower at 30 m. Pass: all four people are confirmed within `--max-error-m` (3 m). The run prints each person's error.
- **`--detector real`**: the real `nidar_pipeline` with TensorRT, on 1920x1200 JPEGs (the camera size in `sim/jetson/air.yaml`) looped from `--images` (a folder on the Jetson). A stale `nidar_pipeline` from an earlier run would send frames to the same port, so the launcher refuses to start while one is alive, with its pose from SITL over TCP. The people in the images are not in the SITL world, so this checks the plumbing and the load: DETECTOR bit, reports at the GCS.
- **`--deliveries N`** (default 2; 0 = survey only): runs D1..DN (2 kits each) on the Jetson, turns on automatic dispatch (without a kit the GCS refuses to confirm a target), and checks that the first task releases, returns and disarms.
- **`--keep`**: leave it running; watch it in the UI (`pixi run ui`).

GCS logs: `runs/jetson-e2e-<time>/`. Drone logs on the Jetson: `~/nidar-apex-luna/runs/jetson-e2e-<time>/logs/` (`air-S1.jsonl`, `detector.log`, `sitl/S1/sitl.log`).

## Before the first flight (field checklist)

Each item is pass/fail. Do them in this order; the first flight only makes sense when 1-6 pass.

| # | Check | How | Pass |
|---|---|---|---|
| 1 | The AR0234 is detected by the Jetson | `ls /dev/video*`, `dmesg | grep -i ar0234`, `make -C uav/edge check-camera CAM=csi` | `/dev/video0` exists and `camera_probe` reports about 30 fps with no gaps. **Not verified: no AR0234 driver for JetPack 4.6.1 was found; it may need Arducam's driver or a device-tree change.** |
| 2 | Frame size and orientation | `camera_probe` saves `runs/edge/snapshots/check-camera.png` | 1920x1200; the top of the picture is towards the nose. If upside down or mirrored, set `--cam-flip` in `CAM_ARGS`. |
| 3 | Pixhawk link | `make -C uav/edge check-pixhawk`, and `dmesg | grep "usb 1-2"` | Attitude 50 Hz, position 10 Hz, 0 CRC errors, GPS fix 3D or better (outdoors). **No repeated `device descriptor read error` or `unable to enumerate` in `dmesg`: on 2026-12-15/16 A Pixhawk USB link dropped repeatedly on the test Jetson (9 disconnects in 1.7 h). Use a short data cable straight into the Jetson, not through a hub; power the Pixhawk from its power module, not USB.** The pipeline reopens a link that is silent for 3 s. |
| 4 | The pipeline's speed on the real camera | `make -C uav/edge run DURATION=60 CAM=csi`, then `make -C uav/edge last` | At least 10 fps and capture-to-result p95 below 1 s. Under 1 s is needed: `survey.pipeline_max_age_s` is 1.0 and `rs_air` skips later frames. (Offline-image numbers on Jetson Nano: 10.8 fps at 1920x1200.) |
| 5 | The detector sees people | Stand in view at the planned height; watch `runs/edge/live/run-*/prev/*.png` | People are boxed; note the distance at which they are lost. |
| 6 | The scout reports | `uav/edge/run_scout.sh ...`, then look at the GCS board and `runs/air-logs/air-S1.jsonl` | `detector stats` lines show `projected` growing and `late`, `no_pose`, `bad` staying near 0; DETECTOR health bit set in the UI. |
| 7 | Calibrate (before trusting accuracy) | ChArUco board for intrinsics (`fx_px, fy_px, cx_px, cy_px`) and lens distortion, markers on the ground for the mount angle, a blinking LED for the camera-to-pose delay (`--cam-latency-ms`) | Reprojection error < 0.3 px (ticket GEO-06). The projection does not model lens distortion yet; a 90° lens needs it. |
| 8 | Record the first flights | `RECORD=1 uav/edge/run_scout.sh ...` | Raw video, frame times and the full-rate pose log are saved for replay. |

What the SITL tests did **not** cover: the real camera, GPS-fix behaviour outdoors, real timing and lens distortion, radio and Wi-Fi loss.

## Fly

On the GCS laptop: `pixi run core` (competition profile in the field), `pixi run mission`, `pixi run ui`.

**Normal way: the GCS button.** On the Jetson run only `rs_air`; it starts and stops `nidar_pipeline` when the operator presses Start or Stop in the GCS ([operate-the-gcs.md](operate-the-gcs.md#start-and-stop-a-scouts-detection)):

```bash
PYTHONPATH=py:shared/py:uav ~/.pixi/bin/pixi run -e air python -m rs_air --callsign S1 --fc /dev/ttyTHS1 --fc-baud 921600 \
  --gcs <laptop-ip>:14551 --air-config config/scout --state-dir ~/rs-state --log-dir ~/rs-logs
```

`config/scout/air.yaml` has `survey.supervise_pipeline: true`. The pipeline's own log is `<log-dir>/pipeline-S1.log`. The "on" state lives in memory only: after a Jetson reboot `rs_air` starts with detection off. Start `rs_air` from a systemd service so it comes back by itself after a reboot, and press Start again. While it is on, the network can drop, return, or the GCS can restart: nothing changes on the drone. Set `stream.enabled: false` in `air.yaml` (the pipeline sends the video; `rs_air`'s own ffmpeg stream would fight it for the camera).

**Manual mode (bench, no GCS):** `uav/edge/run_scout.sh` starts the pipeline and `rs_air` together from the moment you run it; it passes `--no-supervise-pipeline` so the GCS button does nothing.

On the Jetson:

```bash
make -C uav/edge check                    # camera alive at 30 fps, Pixhawk rates, GPS fix
uav/edge/run_scout.sh --callsign S1 --fc /dev/ttyTHS1 --fc-baud 921600 --gcs <laptop-ip>:14551
```

`run_scout.sh` starts `nidar_pipeline` (live camera, Pixhawk USB, publishing to `127.0.0.1:14600`) and `rs_air`. Ctrl-C stops both; if either exits, the other is stopped too. Behind mavlink-router, use `--fc udpin:127.0.0.1:14560` and leave out `--gcs`. Options through the environment: `ENGINE=leaf-n-512x288` (30 fps, lower accuracy), `CAM_ARGS="..."`, `AIR_CONFIG=...`, `RECORD=1` (raw video and the full-rate pose log, for replay).

In the UI, the S1 module line must show **detector ✓** before take-off. It shows ✗ until the pipeline has a GPS fix: frames without a pose are not projected.

## Troubleshooting

First look at the `detector stats` line in `runs/air-logs/air-S1.jsonl` (every 10 s): `received` growing means the pipeline is talking; `late` means frames older than `survey.pipeline_max_age_s`; `no_pose` means no GPS fix or attitude; `bad` means malformed datagrams. A second `nidar_pipeline` running by accident also sends to the same port: check `pgrep -a nidar_pipeline`.

| Symptom | Cause and fix |
|---|---|
| detector ✗, `air-S1.jsonl` says "pipeline frames carry no pose" | No 3D GPS fix yet, or no attitude. `make -C uav/edge check-pixhawk`; wait for the fix outdoors. |
| detector ✗, "frame size does not match config.camera" | `camera.width_px/height_px` differ from the pipeline's frames (`CAM_ARGS`). |
| detector ✗, nothing logged | No datagrams: is `nidar_pipeline` running (`runs/edge/live/run-*/`)? Same port in `--publish-udp` and `survey.pipeline_listen`? |
| `late pipeline frame skipped` in the debug log | Result arrived more than `pipeline_max_age_s` after capture: a slower engine, or the Jetson is overloaded. |
| Targets in the wrong place along the flight direction | Camera timestamp offset: set `--cam-latency-ms` (measure it, EDGE-12). |
| Targets mirrored or rotated | Mount angles or camera orientation (`--cam-flip`). Check on the bench with the projection check in [work-on-geotagging.md](work-on-geotagging.md#test-it). |
| `nidar_pipeline` never gets a heartbeat over TCP/UDP | The port speaks MAVLink 1: set `SERIALn_PROTOCOL 2`. The pipeline parses MAVLink 2 only. |
