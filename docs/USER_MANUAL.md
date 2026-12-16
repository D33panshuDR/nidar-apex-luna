# User manual

For the team installing, running and troubleshooting NIDAR swarm. Short version of each task; the linked guides have the details.

## Install

| Where | Steps |
|---|---|
| GCS laptop (Linux x86-64) | `pixi install`, `pixi run build`, `pixi run gen` ([README](../README.md#install)). `rs_core` needs GCC 15 (C++23). Without a system GCC 15, use conda-forge's: `pixi global install --environment gcc15 gxx=15 gcc=15`, then configure with `CC`/`CXX` set to `~/.pixi/envs/gcc15/bin/x86_64-conda-linux-gnu-{gcc,g++}` and `-DCMAKE_EXE_LINKER_FLAGS=-L$CONDA_PREFIX/lib` inside `pixi run`. |
| Scout Jetson (JetPack 4.6) | From the laptop: `tools/deploy_jetson.sh <user>@<jetson-ip> [--key <ssh-key>]`. Or on the Jetson after `git clone`: `uav/edge/setup_jetson.sh`. No sudo. ([guide](how-to/fly-the-scout-detector.md#set-up-a-jetson)) |
| Other companion computers | `pixi install -e air` ([field-experiments.md](how-to/field-experiments.md#companion-computer)). |

## Run

| Task | Command |
|---|---|
| Whole pipeline in SITL, on the laptop | `RS_ARDUPILOT=/path/to/ardupilot pixi run e2e` |
| SITL with the drone side on the Jetson (simulated detector) | `pixi run jetson-e2e --jetson <user>@<jetson-ip> --gcs-host <laptop-ip>` |
| The same with the real TensorRT detector on images | `... --detector real --images frames-1920x1200` (a folder of 1920x1200 JPEGs on the Jetson, the AR0234 frame size) |
| Choose how many delivery drones run (default 2, 0 = survey only) | `... --deliveries 3` |
| Start/stop a scout's detection from the GCS | Select the scout → **Detection & geotagging → Start / Stop**, or `pixi run rsctl detection S1 on` ([how it behaves](how-to/operate-the-gcs.md#start-and-stop-a-scouts-detection)) |
| SITL test of that button with the real pipeline on the webcam | On the Jetson: `sim/jetson/scout_stack.sh --gcs-host <laptop-ip> --detector supervised --vehicles S1`; then press Start |
| Fly the scout | First go through the [field checklist](how-to/fly-the-scout-detector.md#before-the-first-flight-field-checklist). On the Jetson: `make -C uav/edge check CAM=csi`, then `uav/edge/run_scout.sh --callsign S1 --fc /dev/ttyTHS1 --fc-baud 921600 --gcs <laptop-ip>:14551` |
| Detector alone, live | `make -C uav/edge run DURATION=60` |
| Operator UI | `pixi run ui-build` once, then `pixi run ui` |

## Build ArduCopter SITL on the Jetson

Needed once for `jetson-e2e`. On the Jetson, from the repository:

```bash
nohup sim/jetson/sitl-build/build_sitl.sh ~/sitl47 Copter-4.7.3 > ~/sitl-build.log 2>&1 &
```

About 30 to 60 minutes on a Jetson Nano. Result: `~/sitl47/ardupilot/build/sitl/bin/arducopter` (ArduCopter 4.7.3, matching the drones' Pixhawk; `build_sitl.sh ~/sitl47 Copter-4.7.3`). JetPack 4.6 has no pip and its gcc 7.5 cannot compile ArduPilot 4.5, so the script takes Python tools and GCC 12 (glibc 2.17 sysroot) from `sim/jetson/sitl-build/pixi.toml`.

## Use

- **Detector health.** In the UI's vehicle panel, the scout's module line shows **detector ✓** when `rs_air` receives pipeline frames that carry a pose. It needs a 3D GPS fix.
- **Video.** The Streams tab shows a tile for every connected drone and nothing for drones that are not connected. A scout's tile appears while its detection is running (the video is part of the pipeline).
- **Detection button.** The badge next to Start/Stop shows the drone's real state: RUNNING, STARTING…, STOPPING…, OFF. A reboot of the drone or of `rs_air` returns it to OFF; a network drop or a GCS restart does not change it.
- **Targets.** Scout reports appear on the board. `rs_mission` confirms them by the `fusion` rules and dispatches a delivery drone (manually, or automatically when that is on).
- **Logs.** GCS: `runs/<time>/`. Jetson: `runs/edge/live/run-*/` (pipeline: `summary.json`, `frames.jsonl`, previews) and `runs/air-logs/air-S1.jsonl` (`rs_air`).

## Troubleshoot

| Symptom | What to do |
|---|---|
| detector ✗ | See the table in [fly-the-scout-detector.md](how-to/fly-the-scout-detector.md#troubleshooting). Most often: no GPS fix yet, a frame size different from `config/scout/air.yaml`, or the pipeline is not running. |
| `jetson-e2e` waits for "connected from the Jetson" | Check UDP from the Jetson to the laptop's ports 14551/14561 (firewall), and `--gcs-host`, which must be the laptop's address as the Jetson sees it. Drone logs: `~/nidar-apex-luna/runs/jetson-e2e-*/logs/` on the Jetson. |
| `rs_core` build: `pymavlink` not found | CMake picked up another Python (an activated virtualenv). Configure with `-DPython3_EXECUTABLE=$CONDA_PREFIX/bin/python` inside `pixi run`, from a shell without `VIRTUAL_ENV`. |
| `pixi install` on the Jetson: "__glibc >=2.28" | A conda-forge package needs a newer glibc than JetPack 4.6's 2.27. Pin an older build or a glibc 2.17 sysroot, as `sim/jetson/sitl-build/pixi.toml` does. |
| `nidar_pipeline` has no pose over TCP/UDP | The port speaks MAVLink 1. Set `SERIALn_PROTOCOL 2` (the pipeline parses MAVLink 2 only). |
