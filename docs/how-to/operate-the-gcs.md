# Operate the GCS

This guide is for the person who sits at the laptop during a bench test or a flight. It shows how to start the ground control station (GCS), what each part of the screen does, and how a target goes from a scout's detection to a delivery. For site set-up and flight stages, see [field-experiments.md](field-experiments.md). For the scout's Jetson, see [fly-the-scout-detector.md](fly-the-scout-detector.md).

## What runs where

| Program | Where | Job |
|---|---|---|
| `rs_core` | laptop | Talks to every drone, enforces safety (geofence, failsafes), keeps the target and delivery board. Nothing else talks to a drone. |
| `rs_mission` | laptop | Fuses scout reports into targets, confirms them, picks a delivery drone. Restarting it never touches the drones. |
| UI | laptop | The window you operate. Talks to `rs_core`, receives video. |
| `rs_air` + `nidar_pipeline` | each scout's Jetson | Detect, geotag and report; send video. |
| `rs_air` | each delivery drone's computer | Runs the delivery. |

## Start it (laptop, three terminals, in this order)

Once, after a fresh clone: `pixi install`, `pixi run build`, `pixi run gen`, `pixi run ui-build` (the UI needs Node 20+ and Rust; if `npm` is not found, put Node's folder on `PATH`).

| Terminal | Command | You see |
|---|---|---|
| 1 | `pixi run core` | `rs_core` starts, logs to `runs/<time>-sitl/`. Uses the `sitl` profile; for a real flight use `./build/debug/apps/rs_core/rs_core --config <your-config> --profile competition`. |
| 2 | `pixi run mission` | "connected to rs_core". |
| 3 | `pixi run ui` | The window. The top-left pill turns from "connecting…" to connected, and shows the profile and mission state. |

Then start the drone side: on the scout, `uav/edge/run_scout.sh --callsign S1 --fc ... --gcs <laptop-ip>:14551`. The laptop must allow inbound UDP on the drone's port (S1: 14551) and 5601 for S1's video (5600 + sysid).

**Profiles.** `sitl` and `dev`: no confirmation questions, developer tools shown. `competition`: the UI asks you to confirm every command that acts on a drone (arm, takeoff, goto…), and developer tools are off. Use `competition` for anything real.

## The screen

- **Header.** Connection to `rs_core`, profile, mission state, a "telemetry stale" warning, and three red/amber buttons that act on every drone at once:
  - **HOLD ALL**: every drone brakes and holds position.
  - **RECALL ALL**: every drone returns to launch.
  - **LAND ALL**: every drone lands where it is.
- **Map** (left, top). Each drone, its trail, targets and delivery drop points. Select a drone, then click the map to send it there (a goto).
- **Fleet table** (left, bottom). One row per drone: link, mode, armed, altitude, speed, battery, GPS, health, failsafe, quick buttons. Tick several rows to use **Goto group…**, **RTL group**, **Hold group**. **+ Add drone** and **Remove** change the fleet while running; **Discovered…** lists drones the GCS hears that are not in the fleet (an unknown sysid or the wrong port); **Export** shows the fleet as `fleet.yaml`.
- **Vehicle panel** (right, top). Click a row or marker. It shows the drone's commands (arm, takeoff, mode, goto, RTL, land, hold, servo), **Diagnose link** (plain-language hints when a link misbehaves), and the `rs_air` line: **✓ FC link**, **✓ GCS heard**, **✓ detector** (scouts), **✓ payload** (delivery drones).
- **Targets & deliveries** (right, middle). Every target with its status, why it was or was not confirmed, and every delivery task with its phases. The **auto dispatch** checkbox is here.
- **Events** (right, bottom). Every action and its outcome, filterable by severity.
- **Streams tab.** Live video tiles; click a tile to show that drone alone.
- **Console tab.** A MAVLink command line for one drone ([use-the-mavlink-console.md](use-the-mavlink-console.md)).

## Start and stop a scout's detection

Select a scout and use **Detection & geotagging → Start / Stop** in the Vehicle panel (or `pixi run rsctl detection S1 on|off`). Start switches on the scout's camera, detector, geotagging and reference video together; the video tile appears in the **Streams** tab. Next to the buttons a badge shows the drone's real state (**RUNNING** green, **STARTING…/STOPPING…** amber, **OFF** grey, **NO DATA**); the button that would change nothing is greyed out, and Stop on an armed drone asks for confirmation. The status row `detection` shows the detail:

| Row says | Meaning |
|---|---|
| `OFF` | The pipeline is not running. This is the starting state of every scout. |
| `ON · running` | Detecting, geotagging and streaming. |
| `ON · starting…` | Switched on, the process is starting. |
| `… asked to START/STOP, waiting for the drone (sent N×)` | The drone has not answered yet (network down, drone off). The command is re-sent every second for as long as it takes, and lands the moment the drone is reachable. |
| `OFF · the drone changed on its own (it restarted?)` | The drone rebooted or `rs_air` restarted. Detection is **not** started again by itself: press Start if you want it. |

What to expect when things go wrong:

- **The camera or GPU hangs (the process stays alive but sends no frames):** after 45 s `rs_air` restarts the pipeline by itself; the log says `survey pipeline is running but sends no frames`.

- **Network drops and returns, or the GCS is restarted or rebooted:** nothing changes on the drone. Detection, geotagging and video keep running, and the GCS shows the true state again as soon as it hears the drone. Reports found while it was cut off are held and sent afterwards.
- **The Jetson or `rs_air` restarts:** the scout comes back with detection off. Start it again.
- **The pipeline crashes while it should be on:** `rs_air` restarts it (after 2 s, then 4, 8… up to 30 s).
- **Stop:** the pipeline gets a normal interrupt (it closes the camera and writes its summary) and is killed after 8 s if it does not stop.

## A normal mission

1. **Before launch.** Check every drone row: link healthy, health OK, GPS 3D or better, home set, battery above the limit. Open each drone's vehicle panel: scouts must show **✓ detector**, delivery drones **✓ payload**. **Discovered…** must be empty.
2. **Decide the dispatch mode.** Tick **auto dispatch** *before* the scout launches if you want deliveries to start by themselves. Leave it off to press **Dispatch** yourself.
3. **Fly the scouts.** Take off (vehicle panel → takeoff), then fly them over the area with goto or a planned route (`pixi run plan`, [work-on-planning.md](work-on-planning.md)).
4. **Watch targets appear.** A scout reports a person after two sightings. `rs_mission` merges reports from both scouts, and a target becomes **CONFIRMED** when it has enough observations, enough confidence, a small enough position error and a kit is available. A refusal shows its reasons in the Targets panel.
5. **Delivery.**
   - **Automatic:** `rs_mission` picks the nearest idle, healthy delivery drone with a kit and at least 40 % battery.
   - **Manual:** press **Dispatch** next to the target, or `pixi run rsctl dispatch D1 <lat> <lon>`.
   - The drop point is 2.5 m or more from the person (more when the position is uncertain), on the side the drone comes from.
   - The delivery drone **arms and takes off by itself** when it accepts the task. Phases: ACCEPTED → TAKEOFF → TRANSIT → DESCEND → RELEASING → RELEASED → CLIMBING → RETURNING → DONE.
6. **Close.** After release the target becomes **DELIVERED**. A failed task goes back to CONFIRMED and is retried on another drone, up to three times.
7. **After the flight.** Stop `rs_mission`, then `rs_core` (Ctrl+C) so logs are flushed. Copy the companion logs next to the run (see [field-experiments.md](field-experiments.md#7-after-the-flight)).

## When something goes wrong

| Situation | Do this |
|---|---|
| A drone behaves unexpectedly | The safety pilot takes over with the RC first, then you press **Hold** on that drone. |
| Several drones in doubt | **HOLD ALL**, then sort it out. |
| A delivery must not happen | **Abort** on the task (only works before release). |
| Wi-Fi lost | Each drone's FC failsafe (`FS_GCS`) returns it home after 5 s. There is no backup radio yet. |
| `rs_mission` crashes | Nothing flies on its own. Restart it; it rebuilds from `rs_core`. |
| Scout shows ✗ detector | See the troubleshooting table in [fly-the-scout-detector.md](fly-the-scout-detector.md#troubleshooting); most often no GPS fix yet, or the pipeline is not running. |
| A drone is missing from the fleet table | Check **Discovered…**: wrong port or sysid in `fleet.yaml` or the router. |

## Bench test with one scout and no flight

1. Start the three GCS programs, then `run_scout.sh` on the Jetson with the webcam and the Pixhawk on the desk (props off).
2. The scout's row connects; the vehicle panel shows ✓ FC link, ✓ GCS heard. ✓ detector appears when the pipeline sends frames **with a pose**, which needs a GPS fix, so it stays ✗ indoors.
3. Open the **Streams** tab: the scout's video tile shows the camera.
4. In the **Events** list, watch the module status and the link. Nothing here arms or moves a drone.

## Logs

`runs/<time>-<profile>/` on the laptop: `core.jsonl` (everything), `events.db`, one tlog per drone, the fleet as changed at runtime. Every report has a `report_seq`; every delivery has a correlation id `task-<id>`: grep for them across `core.jsonl`, `mission.jsonl` and the companion `air-*.jsonl`.
