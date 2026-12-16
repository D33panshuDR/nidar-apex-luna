# Architecture

This page explains how NIDAR swarm is put together and why. Read it before changing module boundaries.
It replaces three older design sets, which are kept read-only in `../legacy/`: `architecture/`, `architecture_v2/` and `ip_lora_gcs_architecture/`.

**Goal:** a swarm of UAVs (unmanned aerial vehicles) finds people and drops medical kits next to them. Scout drones geotag people; the ground control station (GCS) confirms each target and sends a delivery drone; the delivery drone releases a kit near the person and returns to launch (RTL).

## Components

```
            UniFi AC mesh Wi-Fi (flat IP network, static IPs)
 ┌──────────── drone (one per airframe) ─────────────┐        ┌─────────────────────── GCS laptop ────────────────────────┐
 │ ArduCopter FC ── serial ── mavlink-router ─────────┼─ UDP ─▶│ rs_core (C++)                                              │
 │                               │                    │  one   │  comms gateway · vehicles · failsafe · fleet admin         │
 │  nidar_pipeline (C++) ─UDP─▶ rs_air (Python)       │  port  │  MissionDesk (targets, delivery tasks) · event store       │
 │                        survey:   geotag → RS_TARGET_REPORT  │  per   │        │ gRPC rs.v1                                        │
 │                        delivery: RS_DELIVERY_TASK → drop    │  drone │  ┌─────┴──────┬─────────────┬──────────┐              │
 │                        both:     RS_MODULE_STATUS 1 Hz      │        │  UI (Tauri)  rs_mission     rsctl      sim/run_e2e  │
 └───────────────────────────────────────────────────┘        └────────────────────────────────────────────────────────────┘
        (later) LoRa radio ─────── fixed message set + heartbeat ──────▶ GCS LoRa node
```

| Part | Path | Language | Job |
|---|---|---|---|
| `rs_core` | `gcs/core/` | C++23 | Owns every MAVLink link. It handles vehicle commands, failsafes, the geofence and deconfliction, runtime fleet admin and connection diagnostics. It also stores targets and delivery tasks (`MissionDesk`). It logs every step: `core.jsonl`, `events.db` and tlogs, all under `runs/<time>/`. |
| `rs_mission` | `gcs/mission/rs_mission/` | Python | A gRPC client of `rs_core`. It fuses scout reports into targets (v1 `CandidateManager`), confirms them with fixed rules (v1 `authorize`), and chooses a drone and a drop point. It also dispatches the drone when automatic dispatch is on. |
| `rs_planning` | `gcs/planning/rs_planning/` | Python | Turns an area and a fleet into per-drone waypoint routes (lawnmower coverage today) and sends them to `rs_core`, which flies them leg by leg with GUIDED gotos (`RouteRunner`). See [work-on-planning.md](../how-to/work-on-planning.md). |
| UI | `gcs/ui/` | Tauri (Rust + TypeScript) | Operations tab: map, fleet table, add/remove drones, connection diagnostics, group goto/RTL, targets and deliveries with timelines, event log. Streams tab: live video of every drone ([work-on-streaming.md](../how-to/work-on-streaming.md)). Console tab: MAVLink command line for one drone ([use-the-mavlink-console.md](../how-to/use-the-mavlink-console.md)). |
| `nidar_pipeline` | `uav/edge/` | C++/CUDA | Scouts only, on the Jetson: camera → TensorRT LEAF-YOLO → pose interpolated at each frame's capture time (its own MAVLink link) → one UDP datagram per frame to `rs_air` ([protocol §5](../reference/protocol.md#5-pipeline-datagrams-nidar_pipeline--rs_air-scout-only), [fly-the-scout-detector.md](../how-to/fly-the-scout-detector.md)). |
| `rs_air` | `uav/rs_air/` | Python | Runs on each companion computer, one role per drone. **Survey:** detections from `nidar_pipeline` (or the simulated detector in SITL) → ground projection with the capture-time pose → tracker → `RS_TARGET_REPORT`, retried until it is acked. **Delivery:** a `DeliveryBehaviour` state machine plus a write-ahead `PayloadController`, with kit sensors, release mechanism and drop-zone check behind protocols ([work-on-delivery.md](../how-to/work-on-delivery.md)). **Video** (any role, off by default): ffmpeg sends H.264 in MPEG-TS over UDP to the GCS, supervised by `rs_air`. |
| `rs_common` | `shared/py/rs_common/` | Python | Code shared by `rs_air` and `rs_mission`: geo/ENU (east-north-up) frames, config models, protocol constants, the generated MAVLink dialect, JSON logging. |
| `rsctl` | `py/rsctl/` | Python | Command-line client for `rs_core`. It is also the client library that `rs_mission` and the end-to-end test use. |
| `sim/` | `sim/` | Python | `sitl_fleet.py` starts one ArduCopter SITL (software-in-the-loop simulator) per drone. `run_e2e.py` runs the whole pipeline; `run_routes.py` flies planned routes. |

## Pipeline

1. **Survey.** The operator sends a scout to an area. Its `rs_air` geotags each detection and reports the track.
2. **Report.** `rs_core` acks the report, keeps the last 200 reports, and publishes a `TargetReported` event.
3. **Decide.** Every second, `rs_mission` reads the board. It fuses new reports and confirms targets that pass the rules. Every refusal comes with its reasons, which appear in the UI. It writes each target back to the core with `UpsertTarget`.
4. **Dispatch.** There are two ways:
   - **Manual** (the default): the operator presses **Dispatch** next to a target.
   - **Automatic:** after the operator turns it on, `rs_mission` picks the nearest idle, healthy drone that has a kit and at least 40 % battery.

   The drop point is 2.5 m from the person, plus extra for position uncertainty, on the side the drone approaches from. `rs_core` checks the geofence and sends `RS_DELIVERY_TASK`.
5. **Deliver.** The delivery drone's `rs_air` runs this sequence: arm and take off in GUIDED mode, fly to the drop point at its altitude band, descend, settle, release, climb, then RTL. It reports every phase. If the FC enters a failsafe (RTL or LAND), the task is aborted and the FC keeps control.
6. **Close.** The task history shows the release, so `rs_mission` marks the target `DELIVERED`. If a task fails without a release, the target goes back to `CONFIRMED` and is retried on a different drone, up to 3 attempts.

Every step carries an id through every log: `track_id` and `report_seq` for reports, the target id, and `task-<id>` for deliveries.

## Design choices

- **One owner per link.** Only `rs_core` talks to the drones. The UI, `rs_mission` and scripts all go through gRPC, so the same safety checks (geofence, deconfliction, confirmation in the competition profile) apply to every client.
- **Python mission logic as a separate process.** Fusion and dispatch rules change often during experiments. Restarting `rs_mission` never touches the links or the drones. It rebuilds its state from the core's board (see [ADR 0001](../adr/0001-stack.md)).
- **State is read back, not assumed.** `rs_mission` derives each target's status from the tasks on the board every second. A manual dispatch from the UI and an automatic one therefore follow the same path.
- **Runtime fleet changes use tombstones.** Removing a drone disables its link and retires the vehicle object instead of destroying it, because queued handlers may still refer to it. Adding it back with the same callsign and port restores it. Every change is written to `<run_dir>/fleet.yaml`; the hand-written `config/fleet.yaml` is never overwritten.
- **Detector in C++, geotagging in `rs_air`.** JetPack 4.6's TensorRT has Python 3.6 bindings only, and the detector needs the GPU pipeline and the pose at each frame's capture time (at 10 m/s, the pose at result time is 1-3 m off). So the C++ pipeline sends detections plus that pose, and `rs_air` keeps projection, tracking and reporting, the same for every frame source.
- **Fail closed on the payload.** If a slot sensor cannot be read, that slot is treated as unusable. A corrupt payload state file means "all slots fired".

## Configuration

| File | Read by | Contents |
|---|---|---|
| `config/fleet.yaml` | core, `rs_mission`, `rs_air` | Origin, GCS ids, pad, and the drones (callsign, sysid, role, UDP port, band, kit servos) |
| `config/policy.yaml` | core, `rs_mission` | Comms timings, health limits, failsafe thresholds, deconfliction, geofence |
| `config/profiles/*.yaml` | core | `dev`, `sitl`, `competition`: gRPC address, dev service, whether interventions need confirmation |
| `config/mission.yaml` (optional) | `rs_mission` | `fusion` and `dispatch` settings (see `rs_common/config.py` `MissionConfig`) |
| `config/air.yaml` (optional) | `rs_air` | Camera, survey (detector, simulated targets), delivery tolerances |

## Not done yet

- **LoRa backup link.** See [protocol](../reference/protocol.md#3-lora-fixed-set-planned).
- **Real camera driver and detector.** `survey.detector: camera` runs the camera pipeline with stubs (`StubCamera`, `StubDetector`). See [work-on-geotagging.md](../how-to/work-on-geotagging.md).
- **Flight-tested detector.** `nidar_pipeline` is tested live on the bench and in SITL on the Jetson, not yet in flight; the flight camera is not calibrated yet. See [fly-the-scout-detector.md](../how-to/fly-the-scout-detector.md).
- **Multiple kits per person.**
- **AMSL altitudes.** Goto uses altitudes relative to home only.
