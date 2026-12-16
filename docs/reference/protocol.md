# Protocols

There are four links, each with one job:

| Link | Between | Carries |
|---|---|---|
| **MAVLink over IP** (UniFi mesh Wi-Fi) | each drone ↔ `rs_core` | ArduPilot MAVLink plus the `RS_*` dialect below. This is the main link. |
| **gRPC `rs.v1`** (localhost or LAN) | `rs_core` ↔ UI, `rs_mission`, `rsctl` | Commands, telemetry, events, fleet admin, targets and deliveries |
| **LoRa** (TarangConnect-LN) | each drone ↔ GCS LoRa module | Backup link: a fixed message set plus status, in GCS-timed slots; see section 3. |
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

## 3. LoRa: backup link frames

The decisions are in [ADR 0004](../adr/0004-lora-fixed-set.md) (a fixed message set), [ADR 0005](../adr/0005-lora-star-topology.md) (star topology and slots) and [ADR 0006](../adr/0006-lora-mission-frames.md) (goto, reports and delivery tasks; slot timing).

- **Code:**
  - C++ `gcs/core/libs/lora/`: frames, hub (beacon and slot timing), MAVLink codec, Tarang and simulated radios.
  - Python `uav/rs_air/lora/`: frames, drone node, radios.
- **Shared test vectors:** `protocol/lora/vectors.json`. Both test suites check them.

### Frame layout

Every frame is a body of at most 16 bytes, followed by a 4-byte MAC. Multi-byte fields are big-endian.

- Body byte 0: `type << 4 | flags`.
- Body byte 1: a sysid. For drone frames it is the sender. For GCS frames it is the target, and 0 means every drone.
- Body byte 2: an 8-bit counter per sender.
- MAC: `HMAC-SHA256(key, "RSL1" + body)[:4]`.

| Type | Dir | Bytes | Body after byte 2 |
|---|---|---|---|
| `STATUS_POS` = 1 | drone → GCS | 8 | mode, battery % (255 unknown), east/north from the mission origin as two 12-bit signed values in 2 m units (±4094 m; -2048 unknown) |
| `STATUS_AUX` = 2 | drone → GCS | 8 | mode, battery %, altitude in 0.5 m (255 unknown), GPS fix (low nibble) and HDOP×2 (high nibble, 15 unknown), delivery phase (low nibble) and kits (high nibble) |
| `ACK` = 3 | drone → GCS | 6 | mode, `cmd << 4 | result`, `cmd_id` |
| `ALERT` = 4 | drone → GCS | 6 | mode, code, argument |
| `BEACON` = 8 | GCS → all | 6 | bit 0 of the flags = GCS app OK; `slot_ms / 10`, `window_ms / 10`, number of slots |
| `CMD` = 9 | GCS → drone or all | 5 | command, `cmd_id` |
| `TASK_STATUS` = 5 | drone → GCS | 8 | mode, task id (u16), `reason << 4 \| phase`, kits bitmask |
| `REPORT` = 6 | drone → GCS | 16 | mode, report seq (u16), track id (u16), east and north (i16, dm), sigma (0.1 m, 255 = 25.5 m or more), confidence %, observations (255 = 255 or more), `multiplicity << 4 \| age_s` (both 15 = 15 or more) |
| `GOTO` = 10 | GCS → drone | 10 | `cmd_id`, east and north (i16, dm), altitude above home (u16, dm) |
| `TASK` = 11 | GCS → drone | 15 | flags bit 0 = abort; task id (u16), target id (u16), east and north (i16, dm), drop altitude (u16, dm), expiry s (u16, 0 = none) |
| `TARGET_ACK` = 12 | GCS → drone | 9 | report seq (u16), target id (u16), state, reason (as `RS_TARGET_ACK`) |

- **Drone flags:** bit 0 armed, bit 1 IP link OK (`rs_air` hears the GCS over IP), bit 2 FC connected, bit 3 FC failsafe.
- **Commands:** `RTL` 1, `HOLD` 2 (BRAKE), `LAND` 3, `RESUME` 4. `RESUME` returns to the mode the drone was in before a LoRa `HOLD`. Code 5 (`GOTO`) appears only in an ACK, answering a `GOTO` frame; a `CMD` frame with code 5 is invalid.
- **Positions** (dm fields) are east and north of the mission origin, ±3276.7 m. A value outside the range is refused at encoding, and the message stays on IP.
- **Results:** `OK` 0, `FAILED` 1, `UNSUPPORTED` 2, `NO_FC` 3.
- **Alerts:** `FC_FAILSAFE` 1 (argument = mode), `BATTERY_LOW` 2, `FC_LOST` 3.
- **Slot order on a drone:** a pending ACK, then a pending ALERT, then a data frame (`TASK_STATUS` before `REPORT`) and a status frame take turns. Status frames alternate `STATUS_POS` and `STATUS_AUX`.
- **Data frames:** a newer report of the same track replaces the queued one, and a report is dropped once acknowledged (over IP or LoRa). Delivery phases are sent in order when they change, and again every 10 s while unchanged. An unsent phase is replaced by the next one unless it is `ACCEPTED`, `RELEASED`, `CONFIRMED`, `DONE`, `ABORTED` or `REJECTED`, so the GCS always sees the release.
- **Window order on the GCS:** `CMD` and task aborts, then `GOTO` and `TASK`, then `TARGET_ACK`. A newer frame of the same kind for a drone replaces the queued one. A `GOTO` is sent up to 3 times until its ACK arrives.

### Rules

- **Key:** hex, at least 16 bytes. It is read from the environment variable named by `lora.key_env` (default `RS_LORA_KEY`), the same on the GCS and on every drone. It is never logged or stored in config files.
- **Replay:** a frame is accepted if its counter is 1 to 127 ahead of the last accepted one (mod 256), or after `resync_s` (10 s) of silence from that sender. Frames with a bad MAC and replays are counted in the `lora` section of `DumpState`.
- **Addressing:**
  - Beacons are broadcast.
  - A command goes unicast to the drone's EUI once the GCS has heard that drone, and is broadcast before that. The target sysid always selects the drone.
- **On the drone:** `GOTO` flies the FC to the point if it is armed and in GUIDED, else it is refused in the ACK. `TASK` and `TARGET_ACK` go to the agent as if they were the MAVLink messages; a task flies at the drone's own `band_m`.
- **On the GCS:** each drone has a LoRa binding next to its IP binding in the comms gateway. The codec turns LoRa into MAVLink, so the rest of `rs_core` sees MAVLink only:
  - each drone frame becomes a `HEARTBEAT`, followed by one of the following, all from compid 1:
    - `RS_VEHICLE_STATUS_COMPACT` for a status frame;
    - `COMMAND_ACK` for an ACK;
    - `STATUSTEXT` for an alert, and for the ACK of a `GOTO`;
    - `RS_DELIVERY_STATUS` for a `TASK_STATUS`;
    - `RS_TARGET_REPORT` for a `REPORT`, observed at the GCS's time of arrival minus the frame's age;
  - `COMMAND_LONG` `DO_SET_MODE` RTL/BRAKE/LAND and `DO_PAUSE_CONTINUE` become `CMD` frames;
  - `SET_POSITION_TARGET_GLOBAL_INT` (relative altitude) becomes `GOTO`, `RS_DELIVERY_TASK` becomes `TASK`, and `RS_TARGET_ACK` becomes `TARGET_ACK`;
  - the telemetry snapshot uses `RS_VEHICLE_STATUS_COMPACT` only for fields whose IP telemetry is more than 2 s old.
- **Heartbeat relay:** while `rs_air` does not hear the GCS over IP but has a beacon less than `lora.beacon_timeout_s` (12 s) old, it sends the GCS heartbeat to the FC at 1 Hz (sysid of the GCS, compid 190). ArduPilot's `FS_GCS` therefore holds off while the backup link is alive.

### Simulated air (SITL)

`lora.device: sim:<base_port>` on both sides:

- node 0 (the GCS) binds `127.0.0.1:<base_port>`;
- the drone with sysid N binds `<base_port> + N`;
- a datagram is the 8-byte sender EUI followed by the sealed frame;
- the EUI of node N is `52:53:00:00:00:00:00:N`.

## 4. Video: H.264 in MPEG-TS over UDP

- **Direction:** drone → GCS, one UDP stream per drone, outside MAVLink.
- **Port:** `base_port + sysid` on the GCS. `base_port` is `stream.base_port` in the drone's `air.yaml` and `RS_VIDEO_BASE_PORT` on the GCS, both 5600 by default.
- **Payload:** MPEG-TS packets (188 bytes, 7 per datagram: `pkt_size=1316`) carrying H.264 baseline, no B-frames, a keyframe every second, no audio.
- **Defaults:** 640×360, 15 fps, 500 kbit/s (`stream:` settings).
- **No handshake:** the drone sends whether or not the GCS listens. Details: [work-on-streaming.md](../how-to/work-on-streaming.md).
