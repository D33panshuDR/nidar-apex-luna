# Run a field experiment

This guide covers flying NIDAR swarm with real drones on a real field: setting up the site, configuring each drone, running the checks, and stepping up from a bench test to the full survey → delivery pipeline. Read [run-sitl.md](run-sitl.md) first. Every step here should already have passed in SITL (software-in-the-loop simulation).

> **Safety comes first, and it is not optional.**
> - Every drone in the air has a safety pilot holding an RC transmitter. They can switch to a manual mode and take control at any time.
> - The GCS operator does not fly drones directly.
> - Follow local aviation rules and your venue's rules: altitude limit, line of sight, people on the field.

## What works in the field today

| Capability | Status in the field |
|---|---|
| Telemetry, goto, hold, RTL, land, group goto/RTL, add/remove drones, link diagnostics | Works. These are the same code paths as in SITL. |
| Delivery to a chosen point (operator dispatch) | Works. The release is **open-loop**: the task reaches `RELEASED`, never `CONFIRMED`, because there are no slot sensors. |
| Survey → target → automatic dispatch | Only with a **virtual casualty**: the simulated detector, fed with real coordinates in `air.yaml`. No camera detector exists yet. |
| LoRa backup link | Works in SITL and with two real modules on one bench machine at SF8 / BW125 (`pixi run lora-e2e`); not yet flown. With Wi-Fi lost, the operator still sees each drone and can send RTL, HOLD, LAND, RESUME and goto; target reports, delivery tasks and delivery phases also go over LoRa, so drops continue. **If both links are lost, ArduPilot's GCS failsafe (`FS_GCS`) takes over.** |

**A delivery drone arms and takes off by itself** when it accepts a task (`DeliveryBehaviour` → `arm_and_takeoff`). Never dispatch to a drone whose pad and propellers are not clear.

## 1. Prepare the site

1. **Network.**
   - Put the UniFi mesh access points so they cover the whole flight area. Check this with the link walk test in step 5.
   - Give every companion computer and the GCS laptop a **static IP** on the same subnet (see [ADR 0002](../adr/0002-mesh-network.md)). Write the addresses down. For example:
     - GCS `192.168.10.2`
     - S1 `192.168.10.21`
     - D1 `192.168.10.31`
2. **GCS firewall.** Allow inbound UDP on every drone's `udp_port` (`14551`… in `fleet.yaml`) and on the discovery port `14550`. For video, also allow `5600 + sysid` for each streaming drone ([work-on-streaming.md](work-on-streaming.md)).
3. **Site configuration.** Copy the config folder once per site and commit it:

   ```bash
   cp -r config config-mysite
   ```

   Then edit these values in `config-mysite/`:

   | File | Key | Set to |
   |---|---|---|
   | `fleet.yaml` | `mission_origin` | A surveyed point at the pad: lat, lon, and ground altitude above mean sea level |
   | `fleet.yaml` | `pad.center`, `pad.cell_m` | The real take-off pad |
   | `fleet.yaml` | `vehicles[*]` | One entry per real drone. Use only the drones you fly that day. |
   | `fleet.yaml` | `vehicles[*].band_m` | A cruise altitude per drone, at least 3 m apart (deconfliction relies on this) |
   | `fleet.yaml` | `vehicles[*].kits` | The servo channel per kit slot, plus release and locked PWM, as measured on the bench |
   | `policy.yaml` | `geofence.polygon` | **The real flight boundary.** The default polygon is the SITL field in Canberra. You can also set it at the field, see [step 4](#set-the-geofence-at-the-field). |
   | `policy.yaml` | `geofence.max_alt_m` | The legal or venue ceiling |
   | `policy.yaml` | `health.min_battery_pct`, `failsafe.*` | Thresholds for your batteries |

   Check the files before going to the field:

   ```bash
   ./build/debug/apps/rs_core/rs_core --config config-mysite --profile competition --check-config
   ```

## 2. Configure each drone

### Flight controller (ArduCopter) parameters

These are the values the SITL launcher uses (`sim/sitl_fleet.py`, `boot_params`). Set them with Mission Planner, QGroundControl or the GCS (below), and save them per airframe.

| Parameter | Value | Why |
|---|---|---|
| `SYSID_THISMAV` (`MAV_SYSID` on 4.7+) | The drone's `sysid` from `fleet.yaml` | The GCS matches drones by sysid |
| `SERIALn_PROTOCOL` / `SERIALn_BAUD` | `2` (MAVLink 2) and your companion's baud, on the port wired to the companion | — |
| `FS_GCS_ENABLE` | `1` (RTL) | Losing the GCS heartbeat on both Wi-Fi and LoRa means coming home. While LoRa is up, `rs_air` relays the heartbeat. |
| `FS_GCS_TIMEOUT` | `5` | — |
| `RTL_ALT` (`RTL_ALT_M` on 4.7+) | The drone's `band_m` | Return in its own altitude band |
| `SERVOn_FUNCTION` | `0` for each kit servo channel | `rs_air` drives it with `DO_SET_SERVO` |
| `SERVOn_TRIM` | The kit's `locked_pwm` | The servo stays locked at boot |
| Battery, fence and EKF failsafes | Your normal settings | The FC failsafes stay in charge. `rs_air` aborts a task and never fights the FC. |

#### Edit parameters from the GCS

Open the *Parameters* tab, choose the drone and press *Read from drone*. The drone must be disarmed, for reading the whole list as well as for writing.

1. Search (several words are allowed, such as `fence alt`) and type new values. Nothing is sent yet.
2. Press *Write changes*. Each value is written, read back and reported. A value the drone did not keep is named in the result.
3. If a parameter needs it, press *Restart autopilot…*.

- **Presets.** *Save as preset…* stores the drone's whole list as `params/<name>.param` in the folder `rs_core` was started with. The format is Mission Planner's, so either program can read the other's files.
- **Compare.** *Compare* (preset) and *Compare with file…* stage the differences for you to review and write. Calibration, sensor and MAVLink ID parameters belong to one airframe: they are listed but not staged.
- **Log.** Every written value is recorded with its old value, in the list on the right and in `events.db`.

The same from a terminal:

```bash
pixi run rsctl param save D1 d1-good.param
```

```bash
pixi run rsctl param diff D1 d1-good.param
```

```bash
pixi run rsctl -y param load D1 d1-good.param
```

#### Change a MAVLink ID

With the drone disarmed, press *Change sysid…* in its vehicle panel, or run `pixi run rsctl -y sysid D1 21 --save`. The GCS writes the ID, restarts the autopilot if it needs that, and changes its own fleet entry once it hears the drone with the new ID. An ID that another drone uses is refused. If the change times out, power-cycle the drone and enter the same new ID again: a drone that already uses it is taken over.

**Then set the same `sysid` in `fleet.yaml` on the drone's companion and restart `rs_air`.** Until then `rs_air` ignores its own autopilot.

To change the GCS's own ID, for example to keep it apart from Mission Planner, press *GCS ID…* above the fleet table, or run `pixi run rsctl -y gcs-sysid 254`. This writes `MAV_GCS_SYSID` (`SYSID_MYGCS` before 4.7) to every connected drone and `gcs.sysid` to `fleet.yaml`. Afterwards:

1. Restart `rs_core` **at once**: the drones no longer count its old ID as their GCS.
2. Set `gcs.sysid` in `fleet.yaml` on every companion and restart `rs_air`.
3. Repeat the change for drones that were not connected; the event log names them.

### Companion computer

Use the slim `air` pixi environment. It solves for `linux-64` and `linux-aarch64` (Raspberry Pi OS 64-bit), and contains only what `rs_air` needs: Python 3.12, pymavlink, pydantic, pyyaml and numpy. There is no C++ toolchain, gRPC or test tooling. Clone the repo at the same git commit as the GCS, then:

```bash
pixi install -e air
```

```bash
pixi run -e air mavlink-py
```

The second command generates the MAVLink dialect into `shared/py/rs_common/dialect/`. Copy your `config-mysite/` folder next to the repo.

**mavlink-router** connects the FC's serial port to the GCS and to `rs_air`. A sample `/etc/mavlink-router/main.conf` for D1 follows. Check the key names against the mavlink-router version you install; this file has not been tested on hardware.

```ini
[UartEndpoint fc]
Device = /dev/serial0
Baud = 921600
# Keeps the GCS reachable when a second ground station is on a telemetry radio; see below.
BlockSrcSysIn = 255

[UdpEndpoint gcs]
Mode = Normal
Address = 192.168.10.2
Port = 14561

[UdpEndpoint rs_air]
Mode = Normal
Address = 127.0.0.1
Port = 14600
```

> **A second ground station (Mission Planner on a telemetry radio) can cut off your commands.** Mission Planner and `rs_core` both use MAVLink sysid 255 by default. ArduPilot forwards Mission Planner's packets from the radio to the companion, so mavlink-router learns that "255 lives on the serial port". It then refuses to send `rs_core`'s packets, which also come from 255, to that port. Telemetry still works, but arming, takeoff and parameters get no answer, and the GCS heartbeat does not reach the autopilot.
>
> `BlockSrcSysIn = 255` on the serial endpoint stops the router from learning this. Restart mavlink-router after changing it. Giving Mission Planner or the GCS ([Change a MAVLink ID](#change-a-mavlink-id)) another sysid also works.

Start `rs_air` in **router mode**, which means without `--gcs`:

```bash
pixi run -e air air --callsign D1 --fc udpin:127.0.0.1:14600 --config config-mysite --state-dir ~/rs-state --log-dir ~/rs-logs
```

- Run both `mavlink-router` and `rs_air` as systemd services, so they restart if the companion reboots in the air.
- `--state-dir` holds the payload write-ahead log. Keep it between flights: it records which slots have already fired.
- **Before each sortie, after loading kits:** if `rs_air` thinks a slot was fired in an earlier flight, delete `~/rs-state/D1` while the drone is on the ground.

### LoRa backup link

One TarangConnect-LN module on the GCS (ROOT) and one on each drone's companion (SLAVE). See [ADR 0005](../adr/0005-lora-star-topology.md), [ADR 0006](../adr/0006-lora-mission-frames.md) and [protocol section 3](../reference/protocol.md#3-lora-backup-link-frames).

1. **Build the driver** on each companion computer, and on the GCS for `tarang_cli`:

   ```bash
   pixi run lora-native
   pixi run build
   ```

2. **Use the same radio settings everywhere.** Pick a channel, a PAN ID and a data rate for the site. Put them in `lora.module` in both `policy.yaml` (GCS) and `air.yaml` (each drone):

   ```yaml
   lora:
     enabled: true
     device: /dev/ttyUSB0
     module: {data_rate: "SF8 / BW125", channel: "865.5", pan_id: "DE6E"}   # labels as tarang_cli info shows them
   ```

   - **Data rate:** use SF8 / BW125 or faster. A frame must fit in a 400 ms slot. At SF8 / BW125 the bench measured 240–290 ms per frame, from the serial write to the module's TX-done. The factory default SF12 / BW125 takes about 1 s and does not fit.
   - **TX power:** on a bench, lower it (`power: "10"`). Two modules side by side at 22 dBm can overload each other's receivers.

   - `rs_core` and `rs_air` write these settings to the module at start, and only when they differ.
   - The role (ROOT or SLAVE) and `confirm` (off) are set by the program and cannot be configured.
   - To check a module by hand: `build/debug/third_party/tarang/tarang_cli --port /dev/ttyUSB0 info` (see `--help`).

3. **Generate one link key per site**, and set it on the GCS and on every drone, for example in the systemd unit's `Environment=`:

   ```bash
   python3 -c "import secrets; print(secrets.token_hex(16))"
   ```

   - `RS_LORA_KEY=<that hex>`. Never put the key in a config file or a log.
   - A drone with a different key is ignored and counted as `rejected_mac` in `rsctl dump`.

4. **Slots.** Each drone transmits in its own slot. The slot is `lora_slot` in `fleet.yaml`, or else the drone's index by sysid, so the default needs no setting. Fly only the drones in `fleet.yaml`.

5. **Bench test before the field:** with both modules on one machine, run `pixi run lora-e2e --gcs-lora /dev/ttyUSB0 --air-lora /dev/ttyUSB1` with `RS_ARDUPILOT` set. It flies a SITL drone, cuts its Wi-Fi link, and brings it home over the real radios.

When Wi-Fi drops, the drone's row in the UI shows `LORA_ONLY`:

- Position (2 m steps), altitude, mode and battery arrive once per LoRa cycle (4 s with 7 drones), or every second cycle while the drone also sends target reports or delivery phases.
- RTL, HOLD, LAND, RESUME and goto work. Goto needs the drone armed and in GUIDED; the answer shows as a status message.
- Target reports, their acknowledgements, delivery tasks and aborts, and delivery phases work. A delivery drone flies a LoRa task at its own `band_m`. Drop points must be within 3276 m of the mission origin.
- Parameters, mission upload and video do not.

> In router mode, the relayed GCS heartbeat (sysid 255, compid 190) also reaches mavlink-router's GCS endpoint. `rs_air` relays only while it does not hear the GCS over Wi-Fi, so `rs_core` normally never sees it. If `rs_core` reports a duplicate GCS right after Wi-Fi comes back, this heartbeat is the cause, and the report clears within seconds.

## 3. Start the GCS

Use one terminal per process.

```bash
./build/debug/apps/rs_core/rs_core --config config-mysite --profile competition
```

```bash
pixi run mission --config config-mysite --log-dir runs/latest
```

```bash
pixi run ui
```

- **Profile:** `competition` asks for confirmation before interventions (arm, takeoff, goto…) and turns off the developer tools. Use `dev` only on the bench.
- **Logs:** `rs_core` writes everything for the session to `runs/<time>-competition/`: `core.jsonl`, `events.db`, `signal.csv` (link quality by position), one tlog per drone, and the fleet as changed at runtime (`fleet.yaml`).

### Get the map ready while you have internet

The map background comes from OpenStreetMap. The UI saves every part you look at, and shows the saved parts when there is no internet. **Before you leave for the field**, start the GCS with a drone (or a geofence draft) at the site, and look at the whole area at the zoom levels you will use.

- Scroll to zoom, drag to move. *Fit* shows every drone and the fence again.
- The bottom right corner shows the coordinates under the cursor.
- Tiles are requested from `tile.openstreetmap.org`, which therefore sees which area you view. Untick *map* to make no requests.

## 4. Pre-flight checks (every sortie)

Do these in the UI with the drones powered on the pad and the propellers off.

### Set the geofence at the field

The map shows the geofence. If it is for another field, the map says how far away it is, and takeoff is refused. To change it, press *Edit fence* and enter the corners in order around the field, in any of these ways:

- click the map;
- carry a drone to each corner and press *Corner at drone* (accurate to a few metres, like its GPS);
- press *Coordinates…* and paste one `lat, lon` per line.

Set the ceiling and press *Apply fence*. The new fence is used at once by every check and by the geofence failsafe. It is refused while a flying drone would be outside it.

- *Save to config* also rewrites the `geofence` section of `policy.yaml` in the folder `rs_core` was started with. **Copy that file to every drone**, and restart `rs_mission`: `rs_air` and `rs_mission` read their own copy at startup.
- *Upload fence* in the vehicle panel writes the polygon to that drone's autopilot, replacing the fence stored there. It does not change the `FENCE_*` parameters: set `FENCE_ENABLE`, `FENCE_TYPE` and `FENCE_ACTION` yourself. The autopilot's own fence is the only one that still works when the link is lost.

The same from a terminal:

```bash
pixi run rsctl -y fence set --alt 45 --save -- <lat>,<lon> <lat>,<lon> <lat>,<lon>
```

### Set the home position

Home is where RTL and the failsafes fly to and land. ArduPilot sets it where the drone is armed. To choose another place, select the drone, then:

- click the map (or type coordinates in the *Goto* fields) and press *Home: Set to target*; or
- press *Home: Set to drone* to use the drone's position.

From a terminal: `pixi run rsctl -y home D1 <lat> <lon>`.

- It must be inside the geofence. Keep the homes of several drones apart: they land there.
- Only the place changes; the home altitude stays. Choose a spot level with the take-off point.
- It also works in flight. It survives arming, but not a restart of the autopilot.

### Run the checklist

Select each drone and press *Pre-flight check*, or run:

```bash
pixi run rsctl preflight D1
```

| Check | Fails or warns when |
|---|---|
| Link, Commands reach the drone | The link is down, or telemetry arrives but the autopilot does not answer (the fleet table then shows `RX ONLY`) |
| GPS and EKF | No 3D fix or no EKF position; few satellites or a high HDOP |
| Geofence | The drone stands outside the fence or too close to its edge, or no fence is set |
| Battery, Battery failsafe | Below `health.min_battery_pct` or `BATT_LOW_VOLT`; the autopilot would only warn |
| GCS failsafe, RC failsafe | `FS_GCS_ENABLE` or `FS_THR_ENABLE` is 0 |
| Autopilot arming checks | `ARMING_SKIPCHK` (4.7+) or `ARMING_CHECK` (older) leaves checks out; the result names them |
| Autopilot's own fence | `FENCE_ENABLE` is 0 |
| rs_air on the drone | Not running, or its detector or payload is not ready |

`FAIL` means do not take off. `UNKNOWN` means the parameter could not be read: try again when the link is `HEALTHY`. The checklist informs you; apart from the geofence, it does not block takeoff.

### Then check by hand

1. **Every drone row shows `HEALTHY` link and health `OK`.** If not, select it → *Diagnose link* and follow the hints. The usual causes are:
   - wrong IP or port in the router;
   - firewall;
   - another ground station with sysid 255, which shows as `RX ONLY` (see the mavlink-router note in step 2);
   - sysid mismatch, which shows as "unexpected sysids";
   - `rs_air` not running, which shows as "no RS_MODULE_STATUS".
2. **The `rs_air` line** (vehicle panel) shows `✓ FC link ✓ GCS heard`. Delivery drones also show `✓ payload`.
3. **GPS fix 3D or better, EKF OK, home set**, and the home position on the map matches the pad.
4. ***Discovered…* is empty.** If it isn't, some drone is not in the fleet or is sending to the wrong port.
5. **Kits are loaded and locked.** Use the vehicle panel to move each kit servo once: *Servo ch* → release PWM, then locked PWM.
6. **Battery is above `health.min_battery_pct`.**
7. **The safety pilot confirms** RC link, mode switch and kill switch.
8. **Everyone knows the abort calls:**
   - **HOLD ALL:** every drone holds position.
   - **RECALL ALL:** every drone does RTL.
   - **LAND ALL:** every drone lands where it is.

## 5. Build up in stages

Do not skip a stage. Move on only when the stage passes, and write down the run directory for each stage.

| Stage | What to do | Passes when |
|---|---|---|
| **0. Bench** (props off, `dev` profile) | Add or remove a drone from the UI. Run *Diagnose link*. Move the kit servos. Dispatch a delivery to a drone on the bench with **arming disabled on the FC** (`ARMING_CHECK` failing on purpose, or no props and safety switch on); check it is rejected or aborted with `ARM_FAILED`, not stuck. | Every action shows in the event log. The task ends `DONE` with a reason. |
| **1. Link walk** | Carry one powered drone (props off) to the edges of the flight area and past each access point. Tick *signal* above the map to see where the link is weak; *By distance…* sums it up. | In *Diagnose link*, loss stays under 10 % and the RTT (round-trip time) under 500 ms. No `NO_LINK` periods longer than `FS_GCS_TIMEOUT`. |
| **2. Single drone, GCS control** | Take off to its band, goto two points, Hold, then RTL from the UI. | Each command's outcome toast is green. The track on the map matches the field. |
| **3. GCS-loss failsafe** | With the drone hovering, unplug the GCS access point or stop `rs_core`. | The drone RTLs after `FS_GCS_TIMEOUT`, and the safety pilot never had to act. |
| **4. Two drones, group commands** | Tick both drones → *Goto group…* → click a point → spacing 8 m. Then *RTL group*. | The drones go to separate slots in their own bands and come home. |
| **5. Delivery to a point** | A delivery drone with a dummy kit, dispatched to a marked spot with `pixi run rsctl dispatch D1 <lat> <lon>`. | Phases go ACCEPTED → TAKEOFF → TRANSIT → DESCEND → RELEASING → RELEASED → CLIMBING → RETURNING → DONE. The kit lands within about 2 m of the mark. |
| **6. Virtual casualty, manual dispatch** | Put a marker on the ground and set its coordinates as `survey.sim_targets` in `config-mysite/air.yaml` on the scout. Fly the scout over it at its band. When the target turns `CONFIRMED`, press *Dispatch*. | The target is reported, confirmed, tasked and delivered. The kit lands 2.5 m or more from the marker. |
| **7. Virtual casualty, automatic dispatch** | Same as stage 6, with *auto dispatch* ticked **before** the scout launches. | Same result, with no operator action between the report and the release. |

### Fly a route of several waypoints

A route makes one drone fly through several points in order. `rs_core` sends one goto per waypoint and the next when the drone is within 2 m.

1. Take off; the drone must be armed in GUIDED.
2. Select it and press *Plan route* under *Route*.
3. Click the map for each waypoint. The map stops moving while you add them; *Fit* shows them all. Click a waypoint to remove it.
4. In the list, change any latitude, longitude, altitude (metres above home) or hold time (seconds to wait there). ↑ and ↓ change the order. *Paste…* takes one `lat, lon[, alt[, hold]]` per line, and *Add Goto point* adds the point typed in the Goto fields.
5. Choose what happens after the last waypoint (*hold*, *RTL* or *land*) and press *Start route*.

- Every waypoint must be inside the geofence, or the whole route is refused.
- *Pause* and *Cancel route* appear under *Route*. Any goto, hold, RTL, land or mode change from the GCS also ends the route.
- Each drone keeps its own plan until you start or discard it.
- From a terminal: `pixi run rsctl -y route start D1 --end rtl -- <lat>,<lon> <lat>,<lon>,<alt>,<hold>`.

### Read the signal map

The map colours every place a drone has been by Wi-Fi level, packet loss or round trip. A white outline marks where the link went down, at the last position received.

| Colour | Wi-Fi level | Loss | Round trip |
|---|---|---|---|
| Green | −65 dBm or better | up to 2 % | up to 150 ms |
| Amber | down to −75 dBm | up to 10 % | up to 500 ms |
| Red | below −75 dBm | over 10 % | over 500 ms |

- The Wi-Fi level is what the drone's companion receives, and needs the current `rs_air` there. Loss and round trip need nothing on the drone.
- Samples are taken once per second and drone, only with a GPS position. *Clear* starts a new map; `signal.csv` in the run directory keeps every sample.
- From a terminal: `pixi run rsctl signal D1 --band 50`, or `pixi run rsctl signal --csv > walk.csv`.

## 6. Abort procedures

| Situation | Action |
|---|---|
| A drone behaves unexpectedly | The safety pilot switches to a manual mode first. Then the operator presses *Hold* on that drone. |
| Several drones in doubt | **HOLD ALL**, then sort it out. |
| A delivery must not happen | *Abort* on the task in *Targets & deliveries*. This only works before release; after release the drone is already climbing home. |
| GCS laptop crashes | Every drone RTLs after `FS_GCS_TIMEOUT` (5 s). |
| `rs_mission` crashes | Nothing flies on its own. Restart it; it picks up the targets from `rs_core`. |
| `rs_air` crashes mid-task | The FC keeps its last GUIDED target. The safety pilot takes over or the operator sends RTL. On restart, the payload log stops a slot from being fired twice. |

## 7. After the flight

1. Stop `rs_mission`, then `rs_core` (Ctrl+C), so the logs are flushed.
2. Copy the companion logs next to the GCS run:

   ```bash
   rsync -a pi@192.168.10.31:rs-logs/ runs/latest/air-D1/
   ```

3. Download the FC dataflash logs (`.BIN`) with Mission Planner or QGroundControl, and store them in the same run directory.
4. Write a short note in `runs/latest/NOTES.md`:
   - stage, weather and wind;
   - drones and batteries;
   - what passed and what failed;
   - the event sequence numbers of anything odd.
5. Replay what happened:

   ```bash
   pixi run rsctl --json events --replay 1000 > runs/latest/events.json
   ```

   Do this before stopping `rs_core`. Alternatively, open `events.db` with `sqlite3` afterwards.

Every delivery can be traced across all logs by its correlation id `task-<id>`, and every report by `report_seq`. Grep for them in `core.jsonl`, `mission.jsonl` and `air-*.jsonl`.
