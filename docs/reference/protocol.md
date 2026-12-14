# Protocols

There are four links, each with one job:

| Link | Between | Carries |
|---|---|---|
| **MAVLink over IP** (UniFi mesh Wi-Fi) | each drone ↔ `rs_core` | ArduPilot MAVLink plus the `RS_*` dialect below. This is the main link. |
| **gRPC `rs.v1`** (localhost or LAN) | `rs_core` ↔ UI, `rs_mission`, `rsctl` | Commands, telemetry, events, fleet admin, targets and deliveries |
| **LoRa** | each drone ↔ GCS LoRa node | Backup link: a fixed message set plus a heartbeat. *Not built yet*; see section 3. |
| **Video over UDP** (same mesh) | each streaming drone → GCS UI | H.264 in MPEG-TS, one port per drone; see section 4. |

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
| 52501 | `RS_TARGET_ACK` | GCS → scout | Receipt for `report_seq` (`state` 1 = reported). The scout re-sends a report every 2 s, up to 5 times, until it is acked. |
| 52505 | `RS_DELIVERY_TASK` | GCS → delivery drone | Fields: `task_id`, drop point `lat`/`lon`, `drop_alt_dm`, `cruise_alt_dm`, `expiry_s`, `slot` (255 = any), `action` (0 start, 1 abort). Re-sent at 1 Hz until the drone answers. |
| 52506 | `RS_DELIVERY_STATUS` | delivery drone → GCS | `task_id`, `phase`, `kits` bitmask, `reason`. Sent on every phase change, and at 1 Hz while a task is active. |
| 52507 | `RS_MODULE_STATUS` | drone → GCS, 1 Hz | `rs_air` health for the connection-debug panel: `role`, `health` bits, `uptime_s`, `version`. |
| 52502–52504 | `RS_VEHICLE_STATUS_COMPACT`, `RS_GCS_BEACON`, `RS_DROP_STATUS` | | Reserved for the LoRa bridge. Not used on IP. |

`rs_air` also sends the standard `NAMED_VALUE_FLOAT` with the name `WIFI_RSSI` at 1 Hz: the Wi-Fi level its computer receives, in dBm. It is left out when the computer has no Wi-Fi connection, and in simulation (`--gcs` on this host).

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
