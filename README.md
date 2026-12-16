# NIDAR swarm

NIDAR swarm is the ground control station (GCS) and on-drone software for a search-and-rescue UAV swarm. Scout drones geotag people; the GCS confirms each target and sends a delivery drone; the delivery drone drops a medical kit beside the person and returns to launch.

It is for the team developing and flying the system. Design: [docs/explanation/architecture.md](docs/explanation/architecture.md).

| Part | Path | What it is |
|---|---|---|
| `rs_core` | `gcs/core/` | C++23 GCS core. Owns the MAVLink links, failsafes, fleet admin and the target/delivery board. Serves gRPC. |
| `rs_mission` | `gcs/mission/` | Python. Fuses target reports, confirms targets, dispatches delivery drones. |
| `rs_planning` | `gcs/planning/` | Python. Plans per-drone waypoint routes (area coverage) for `rs_core` to fly. |
| UI | `gcs/ui/` | Tauri desktop app for the operator. |
| `rs_air` | `uav/rs_air/` | Python. Runs on each drone's companion computer: geotagging (scouts) or delivery (delivery drones). |
| `nidar_pipeline` | `uav/edge/` | C++/CUDA. The scouts' person detector on the Jetson: camera, TensorRT LEAF-YOLO, pose at capture time; feeds `rs_air`. |
| Protocols | `protocol/` | MAVLink `rescueswarm` dialect and gRPC `rs.v1` protos. See [docs/reference/protocol.md](docs/reference/protocol.md). |

## Prerequisites

- Linux x86-64 with the system GCC 15 (C++23), used through pixi.
- [pixi](https://pixi.sh) (tested with 0.66). It provides CMake, gRPC, Python 3.12 and the other dependencies.
- For the UI:
  - Node.js (tested with 26);
  - Rust (tested with 1.87);
  - the WebKitGTK 4.1 and GTK 3 development packages from your distribution.
- For simulation: an ArduPilot tree with `build/sitl/bin/arducopter` built. Point `RS_ARDUPILOT` at it.
- On a drone's companion computer (`linux-64` or `linux-aarch64`): only pixi. Use the slim `air` environment: `pixi install -e air`. See [field-experiments.md](docs/how-to/field-experiments.md#companion-computer).
- On a scout's Jetson (JetPack 4.6): also JetPack's CUDA, TensorRT and GStreamer. `uav/edge/setup_jetson.sh` installs pixi and builds the detector; no sudo.

## Install

```bash
pixi install
```

```bash
pixi run build
```

```bash
pixi run gen
```

`gen` creates the Python gRPC stubs (`py/rs/`) and the MAVLink dialect (`shared/py/rs_common/dialect/`). Both are generated, not committed.

## Minimal example: the whole pipeline in SITL

```bash
RS_ARDUPILOT=/path/to/ardupilot pixi run e2e
```

This starts `rs_core`, two SITL drones (S1 scout, D1 delivery), one `rs_air` per drone and `rs_mission`. It then flies S1 over a simulated casualty and checks each step: report → confirm → dispatch → release → RTL → disarm. It prints a timeline and exits 0 on success. All logs go to `runs/e2e-<time>/`.

To watch it in the UI, run with `--keep` and start the UI in another terminal:

```bash
RS_ARDUPILOT=/path/to/ardupilot pixi run e2e --keep
```

```bash
pixi run ui-build
```

```bash
pixi run ui
```

More ways to run it: [docs/how-to/run-sitl.md](docs/how-to/run-sitl.md).

Flying real drones: [docs/how-to/field-experiments.md](docs/how-to/field-experiments.md).

Waypoint routes and planning (`pixi run plan`, `pixi run sim-routes`): [docs/how-to/work-on-planning.md](docs/how-to/work-on-planning.md).

Geotagging (camera driver, detector, projection, fusion): [docs/how-to/work-on-geotagging.md](docs/how-to/work-on-geotagging.md).

Short version of every task (install, run, troubleshoot): [docs/USER_MANUAL.md](docs/USER_MANUAL.md). Components, data flow and how to extend the scout detection: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

How to start and operate the GCS (the screen, a normal mission, abort procedures): [docs/how-to/operate-the-gcs.md](docs/how-to/operate-the-gcs.md).

The scouts' Jetson detector: set-up, wiring, the SITL test on the Jetson (`pixi run jetson-e2e`) and flying: [docs/how-to/fly-the-scout-detector.md](docs/how-to/fly-the-scout-detector.md).

Delivery (kit sensors, release mechanism, drop-zone check, dispatch): [docs/how-to/work-on-delivery.md](docs/how-to/work-on-delivery.md).

Sending a drone MAVLink commands by hand, like the MAVProxy command line (the Console tab, `pixi run rsctl console S1`): [docs/how-to/use-the-mavlink-console.md](docs/how-to/use-the-mavlink-console.md).

Live video from the drones, the Streams tab, and a demo with a test video (`pixi run fetch-test-video`, `pixi run stream-demo`): [docs/how-to/work-on-streaming.md](docs/how-to/work-on-streaming.md).

## Tests and checks

| Command | Runs |
|---|---|
| `pixi run test` | C++ unit tests (ctest), then pytest |
| `pixi run lint` | ruff |
| `pixi run typecheck` | mypy |
| `pixi run ui-check` | TypeScript type check (`gcs/ui`, after `npm ci`) |
| `pixi run ui-lint` | `cargo clippy -D warnings` for the Tauri backend |
| `pixi run ui-test` | Rust unit tests of the Tauri backend |
| `pixi run ui-test-ts` | Unit tests of the UI's TypeScript logic (Node) |
| `make -C uav/edge test` | On a Jetson: `nidar_pipeline` unit tests (MAVLink parser, pose buffer, GPU kernels) |
| `pixi run jetson-e2e --jetson USER@HOST --gcs-host IP` | SITL with the drone side on a Jetson ([guide](docs/how-to/fly-the-scout-detector.md#test-in-sitl-on-the-jetson)) |
| `pixi run ui-test-video` | The video receiver's tests, including one that streams through real ffmpeg (needs ffmpeg) |

## Configuration

| Item | Type | Default | Meaning |
|---|---|---|---|
| `config/fleet.yaml` | file | required | Drones: callsign, sysid, role, GCS UDP port, altitude band, kit servos |
| `config/fleet.yaml`: `gcs.sysid` | int | `255` | The GCS's MAVLink ID; must match on the GCS and every drone's companion |
| `config/params/<name>.param` | file | none | Parameter presets saved from the UI or `rsctl`, in Mission Planner's format |
| `config/policy.yaml` | file | required | Comms timings, health limits, failsafe thresholds, deconfliction, geofence |
| `config/profiles/<name>.yaml` | file | `sitl` | `dev`, `sitl`, `competition`: gRPC address, dev tools, confirmation of interventions |
| `config/mission.yaml` | file | defaults | `rs_mission` fusion and dispatch settings |
| `config/air.yaml` | file | defaults | `rs_air` camera, survey and delivery settings |
| `rs_core --discovery-port` | int | `14550` | UDP port that lists drones not in the fleet (0 = off) |
| `RS_ARDUPILOT` | env | none | ArduPilot tree for SITL |
| `RS_CORE_ADDR` | env | `127.0.0.1:50051` | gRPC address used by the UI and `rsctl` |
| `RS_VIDEO_BASE_PORT` | env | `5600` | The UI receives each drone's video on this port + sysid ([streaming guide](docs/how-to/work-on-streaming.md)) |
| `PIXI_CACHE_DIR` | env | pixi default | Optional: keep the pixi package cache on the project disk |

The old code and design documents are in `../legacy/`, read-only.
