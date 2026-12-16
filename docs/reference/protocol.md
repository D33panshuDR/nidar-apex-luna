# Protocols

There are five links, each with one job:

| Link | Between | Carries |
|---|---|---|
| **MAVLink over IP** (UniFi mesh Wi-Fi) | each drone ↔ `rs_core` | ArduPilot MAVLink plus the `RS_*` dialect below. This is the main link. |
| **gRPC `rs.v1`** (localhost or LAN) | `rs_core` ↔ UI, `rs_mission`, `rsctl` | Commands, telemetry, events, fleet admin, targets and deliveries |
| **LoRa** | each drone ↔ GCS LoRa node | Backup link: a fixed message set plus a heartbeat. *Not built yet*; see section 3. |
| **Video over UDP** (same mesh) | each streaming drone → GCS UI | H.264 in MPEG-TS, one port per drone; see section 4. |
| **Pipeline datagrams** (localhost, on the scout) | `nidar_pipeline` → `rs_air` | One JSON datagram per camera frame: detections and the pose at capture time; see section 5. |

## 1. MAVLink: the `rescueswarm` dialect

- **Source:** `protocol/mavlink/message_definitions/rescueswarm.xml`. It includes `ardupilotmega.xml`.
- **Generated code:**
  - C headers, generated at build time (`gcs/core/third_party/mavlink`).
  - Python, from `pixi run mavlink-py`, written to `shared/py/rs_common/dialect/rescueswarm.py`. This file is not committed.
- **Message ids:** 52500–52599.
- **Who sends what:** `rs_air` sends from component 191 (`MAV_COMP_ID_ONBOARD_COMPUTER`) using the drone's sysid. `rs_core` sends from `gcs.sysid` (default 255), compid 190. `rs_air` listens only to the `gcs.sysid` in its own `fleet.yaml`.

### Messages

| Id | Message | Direction | Purpose |
|---|---|---|---|
| 52500 | `RS_TARGET_REPORT` | scout → GCS | A person found by geotagging. Fields: `lat`/`lon` degE7, `sigma_cm`, `confidence` %, `multiplicity`, `track_id`, `n_obs`, `report_seq`, `observed_unix_us`. |
| 52501 | `RS_TARGET_ACK` | GCS → scout | Receipt for `report_seq` (`state` 1 = reported). The scout re-sends a report every 2 s until it is acked, however long that takes (only while the GCS is heard). |
| 52505 | `RS_DELIVERY_TASK` | GCS → delivery drone | Fields: `task_id`, drop point `lat`/`lon`, `drop_alt_dm`, `cruise_alt_dm`, `expiry_s`, `slot` (255 = any), `action` (0 start, 1 abort). Re-sent at 1 Hz until the drone answers. |
| 52506 | `RS_DELIVERY_STATUS` | delivery drone → GCS | `task_id`, `phase`, `kits` bitmask, `reason`. Sent on every phase change, and at 1 Hz while a task is active. |
| 52507 | `RS_MODULE_STATUS` | drone → GCS, 1 Hz | `rs_air` health for the connection-debug panel: `role`, `health` bits, `uptime_s`, `version`, `state` (a delivery drone: the delivery phase; a scout: the survey bits below). |
| 52508 | `RS_MODULE_COMMAND` | GCS → companion | Switch a module on or off. Fields: `cmd_seq`, `target_system`, `module` (1 = survey pipeline: camera, detector, geotagging, video), `enable` (0 stop, 1 start). **Level-triggered**: the core re-sends it every second, with no limit, until `RS_MODULE_STATUS.state` shows the requested state. A drone that is already in that state changes nothing. |
| 52502–52504 | `RS_VEHICLE_STATUS_COMPACT`, `RS_GCS_BEACON`, `RS_DROP_STATUS` | | Reserved for the LoRa bridge. Not used on IP. |

`rs_air` also sends the standard `NAMED_VALUE_FLOAT` with the name `WIFI_RSSI` at 1 Hz: the Wi-Fi level its computer receives, in dBm. It is left out when the computer has no Wi-Fi connection, and in simulation (`--gcs` on this host).

### Survey pipeline switch (scouts)

`RS_MODULE_STATUS.state` of a scout: bit 0 (`ON`) = the operator switched the pipeline on, bit 1 (`RUNNING`) = its process is running. The rules:

- **The command is acknowledged by the status, not by a reply.** The core keeps sending `RS_MODULE_COMMAND` once a second until `state & 1` equals the request, however long that takes (a network outage, a drone that is off). A newer command replaces an unconfirmed older one.
- **After the drone confirms, the GCS never re-sends.** The `ON` bit lives in the drone's memory only, so a Jetson that reboots or an `rs_air` that restarts returns to the starting state (off), and the GCS shows a warning event instead of starting it again.
- **The network does not stop detection.** A started pipeline keeps running (camera, detector, geotagging, video) while the link is down and when the GCS restarts. Only a command, a crash that cannot be restarted, or the death of `rs_air` stops it.
- **Reports are kept until acknowledged.** A track report is never given up; while the GCS is not heard they wait, and when it is heard again they go out at most 10 per step, oldest first.
- **Video does not depend on the network.** The pipeline sends it with its own socket and counts send errors; they never reach the camera.

### Delivery phases (`RS_DELIVERY_STATUS.phase`)

`0 IDLE`, `1 ACCEPTED`, `2 TAKEOFF`, `3 TRANSIT`, `4 DESCEND`, `5 RELEASING`, `6 RELEASED`, `7 CONFIRMED`, `8 CLIMBING`, `9 RETURNING`, `10 DONE`, `11 ABORTED`, `12 REJECTED`.

- A task always ends with `DONE`, even after `ABORTED`. `reason` says how it ended.
- The GCS adds two phases of its own:
  - `PENDING`: sent, but no answer yet.
  - `UNANSWERED`: the GCS gave up after 10 sends.
- `RELEASED` means the servo moved. `CONFIRMED` means a slot sensor saw the kit leave. Drones without sensors never report `CONFIRMED`.

### Delivery reasons (`reason`)

`0` none, `1 BUSY`, `2 NO_KITS`, `3 NOT_READY` (FC link, EKF, GPS fix, or the drop-zone check is down), `4 TIMEOUT`, `5 EXPIRED`, `6 OPERATOR_ABORT`, `7 RELEASE_FAILED`, `8 FC_FAILSAFE`, `9 ARM_FAILED`.

### Module health bits (`RS_MODULE_STATUS.health`)

| Bit | Value | Meaning |
|---|---|---|
| 0 | 1 | FC link |
| 1 | 2 | GCS heard in the last 3 s |
| 2 | 4 | Detector OK (survey) |
| 3 | 8 | Payload has a usable kit (delivery) |
| 4 | 16 | LoRa OK |

The wire values are mirrored in `shared/py/rs_common/protocol.py` and `gcs/core/libs/app/include/rs/app/mission_desk.hpp`. Change all three together, and add a round-trip test on both sides:

- `tests/common/test_protocol.py`
- `gcs/core/libs/mavlink/test/util_test.cpp`

### Routing on a drone

- **Field:** `mavlink-router` on the companion computer.
  - It connects the FC serial port to UDP towards the GCS, and to a local UDP endpoint for `rs_air`.
  - `rs_air` runs in **router mode** (`--fc udpin:…`). It sees GCS traffic because the router forwards everything.
- **SITL (no router installed):** `rs_air` runs in **bridge mode** (`--fc tcp:… --gcs host:port`).
  - It forwards every FC message to the GCS.
  - It forwards every non-`RS_*` GCS message to the FC.
  - It handles `RS_*` messages itself.
  - `rs_core` cannot tell the two modes apart.

`rs_core` expects **one UDP peer per drone**: one port per drone (`udp_port` in `fleet.yaml`), and it learns the remote address from the first datagram.

## 2. gRPC: `protocol/proto/rs/v1/*.proto`

| Service | Purpose |
|---|---|
| `VehicleService` | Arm, disarm, mode, takeoff, goto, hold, RTL, land, servo, params. `vehicle` can be a callsign, a sysid, `all`, `scouts`, `delivery`, or a comma list such as `S1,D2`. |
| `FleetService` | List vehicles and stream telemetry. Also: **AddVehicle / RemoveVehicle** (at runtime), **GetDiagnostics** (connection debugging, as JSON with plain-language `hints`), **ListDiscovered** (MAVLink systems heard that are not in the fleet), **ExportFleet** (the current fleet as YAML), **GotoGroup** (several drones to one point, spread on a circle), **GetGeofence / SetGeofence** (3–70 corners and a ceiling up to 120 m, for the whole fleet, effective at once; `save` also writes `policy.yaml`), **UploadGeofence** (the polygon to one disarmed drone's autopilot, over the MAVLink mission protocol), **RunPreflight** (checklist for one drone with PASS, WARN, FAIL or UNKNOWN per check; reads parameters, so it takes up to about 7 s). `Telemetry.uplink_state` is `BLOCKED` when telemetry arrives but the autopilot has not answered TIMESYNC for `comms.uplink_timeout_s`. |
| `TargetService` | **GetBoard** (raw reports, fused targets, delivery tasks with phase history, `rs_air` module status, auto-dispatch flag), **UpsertTarget** (written by `rs_mission`), **DispatchDelivery**, **AbortDelivery**, **SetAutoDispatch**. |
| `RouteService` | Waypoint following for one drone: **FollowRoute** (1–500 waypoints, altitude 0 = band, `hold_s`, `acceptance_m`, `on_end` hold/RTL/land, `leg_timeout_s`), **PauseRoute**, **ResumeRoute**, **CancelRoute**, **ListRoutes**. Any operator movement command to the drone ends its route. See [work-on-planning.md](../how-to/work-on-planning.md). |
| `MissionService` | Abort (hold all, land all), recall all, mission state, state dump. |
| `EventService` | A stream of every event, with replay. |
| `DevService` | Fault injection, failsafe injection and log levels. Only available in the `dev` and `sitl` profiles. |
| `ConsoleService` | **Run**: one MAVLink console line for one drone (`mode GUIDED`, `long DO_SET_SERVO 9 1900`, `watch ATTITUDE`), with the output streamed back as `ConsoleOutput` lines ending in one RESULT or ERROR. It goes through the same policy and audit as the commands above. Raw `MAV_CMD`s (`long`, `request`, `rate`) need the `dev` or `sitl` profile. See [use-the-mavlink-console.md](../how-to/use-the-mavlink-console.md). |

Commands return a `CommandAck` straight away. A business error comes back as `accepted=false` with a typed `ErrorInfo`, not as a gRPC error. The outcome of a command arrives later as an event carrying the same correlation id.

### Events of the pipeline

Each of these is also recorded in `events.db` and `core.jsonl`:

| Event | Sent when |
|---|---|
| `TargetReported` | A scout report arrives |
| `TargetUpdated` | A target's status changes |
| `AutoDispatchChanged` | Automatic dispatch is switched on or off |
| `DeliveryDispatched` | A task is sent (correlation id `task-<id>`) |
| `DeliveryPhase` | A task changes phase (correlation id `task-<id>`) |
| `DeliveryAbortRequested` | Someone asks to abort a task (correlation id `task-<id>`) |
| `DeliveryUnanswered` | The GCS gives up re-sending a task (correlation id `task-<id>`) |
| `ModuleHealth` | `rs_air` health bits change |
| `UplinkStateChanged` | Commands stop or start reaching a drone while its telemetry keeps arriving (`details.to` is `BLOCKED` or `OK`) |
| `DuplicateGcs` | Another ground station with our sysid is heard on a drone's port |
| `GeofenceChanged` | The fleet geofence is replaced; `details` has the corners and the ceiling |
| `VehicleAdded` | A drone is added at runtime |
| `VehicleRemoved` | A drone is removed at runtime |
| `RouteStarted`, `RouteWaypointReached`, `RoutePaused`, `RouteResumed` | A route starts, reaches a waypoint, pauses or resumes (correlation id `route-<id>`) |
| `RouteCompleted`, `RouteAborted` | A route ends; `details.reason` says why (correlation id `route-<id>`) |

## 3. LoRa: fixed set (planned)

- **Status:** not built yet. This is the next step after the IP pipeline.
- **Frames:** fixed binary frames of 8 bytes or fewer, plus a 4-byte MAC. There is no MAVLink on LoRa.
  - **Heartbeat** (drone → GCS, and the GCS beacon): sysid, mode, armed, battery %, lat/lon packed to decimetres, link flags.
  - **Commands** (GCS → drone): `RTL`, `HOLD`, `LAND`, `RESUME`, `RTL_ALL`, `LAND_ALL`, each with a `cmd_id`.
  - **Replies:** `ACK(cmd_id)`, plus `ALERT(code)` from a drone.
- **Heartbeat relay:** while LoRa beacons are fresh, `rs_air` keeps sending the GCS heartbeat to the FC. This means ArduPilot's `FS_GCS` failsafe holds off while the backup link is alive.
- **Planned code:**
  - The codec and shared test vectors: `uav/rs_air/lora/` (Python) and a core adapter (C++).
  - A simulated LoRa adapter for SITL tests.
  - The Tarang hardware driver, which stays a stub until bench tests.

## 4. Video: H.264 in MPEG-TS over UDP

- **Direction:** drone → GCS, one UDP stream per drone, outside MAVLink.
- **Port:** `base_port + sysid` on the GCS. `base_port` is `stream.base_port` in the drone's `air.yaml` and `RS_VIDEO_BASE_PORT` on the GCS, both 5600 by default.
- **Payload:** MPEG-TS packets (188 bytes, 7 per datagram: `pkt_size=1316`) carrying H.264 baseline, no B-frames, a keyframe every second, no audio.
- **Defaults:** 640×360, 15 fps, 500 kbit/s (`stream:` settings).
- **No handshake:** the drone sends whether or not the GCS listens. Details: [work-on-streaming.md](../how-to/work-on-streaming.md).

## 5. Pipeline datagrams: `nidar_pipeline` → `rs_air` (scout only)

- **Where:** inside one scout's companion computer (Jetson). `nidar_pipeline` (`uav/edge`, C++, TensorRT) sends; `rs_air` with `survey.detector: pipeline` receives (`uav/rs_air/geotag/pipeline_source.py`).
- **Transport:** UDP, one datagram per processed frame, fire-and-forget. Default `127.0.0.1:14600`: `nidar_pipeline --publish-udp` and `survey.pipeline_listen` must match.
- **Encoding:** UTF-8 JSON, one object per datagram, at most 64 KB. The sender keeps at most `--publish-max-dets` (200) detections, highest confidence first.
- **Clock:** `t_capture_ns` is the frame's capture time on the host's realtime clock (`CLOCK_REALTIME`), which `rs_air` reads with `time.time()`. Both run on the same computer, so no synchronisation is needed.

| Field | Type | Meaning |
|---|---|---|
| `v` | int | Message version, `1`. `rs_air` refuses other versions. |
| `frame` | int | Frame counter of the pipeline (gaps = frames dropped before detection). |
| `t_capture_ns` | int | Capture time, ns, realtime clock (camera sensor timestamp mapped to realtime, minus `--cam-latency-ms`). |
| `image_wh` | [int, int] | Size of the image the detector saw, pixels. Must equal `camera.width_px` × `camera.height_px` in `air.yaml`. |
| `dets` | [[x1, y1, x2, y2, conf, class], …] | Boxes in image pixels (0,0 = top left), confidence 0..1, model class id (LEAF-YOLO VisDrone: 0 pedestrian, 1 people). |
| `pose.local_status`, `pose.global_status` | string | Pose lookup at `t_capture_ns`: `ok`, `too_old`, `not_yet`, `gap` or `empty`. |
| `pose.q_enu_body_wxyz` | [float × 4] | Attitude at capture: FLU body in ENU (the MAVROS convention), from ATTITUDE_QUATERNION, interpolated (slerp). Present when `local_status` is `ok`. |
| `pose.p_enu` | [float × 3] or nulls | EKF local position (ENU, m). `null` until the EKF has a position. Not used by `rs_air`. |
| `pose.lat_lon_alt` | [deg, deg, m] | Position at capture from GLOBAL_POSITION_INT (altitude AMSL), interpolated. Present when `global_status` is `ok` (needs a 3D GPS fix). |
| `pose.rel_alt_m` | float | Height above home at capture, m. `rs_air` uses it as the height above the ground plane. |

`rs_air` uses a frame only if both statuses are `ok`. It projects the newest frame received since its last survey step (`camera.detect_fps`), skips frames older than `survey.pipeline_max_age_s` when they arrive, and clears the DETECTOR health bit when no datagram has come for `survey.pipeline_stale_s`, or when frames carry no pose, or when the image size is wrong.

Example (one person):

```json
{"v":1,"frame":4711,"t_capture_ns":1765635000123456789,"image_wh":[1280,720],
 "dets":[[612.0,340.5,640.2,398.0,0.81,0]],
 "pose":{"local_status":"ok","global_status":"ok","p_enu":[12.1,40.3,30.2],
         "q_enu_body_wxyz":[0.7071,0.0,0.0,0.7071],"lat_lon_alt":[-35.3629,149.1653,614.2],"rel_alt_m":30.2}}
```

Change this contract in three places together: `uav/edge/src/pipeline/pipeline_main.cpp` (`FrameMessage`), `uav/rs_air/geotag/pipeline_source.py` (`parse_message`) and `sim/fake_pipeline.py`; extend `tests/air/test_pipeline_source.py`.
