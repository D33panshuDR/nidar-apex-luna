# Work on route planning

This guide is for anyone changing how drones are routed: adding a search pattern, tuning the coverage planner, or changing how routes are flown. It covers where the code lives, how a route travels from a planner to a drone, how to add a planner, and how to test it, from unit tests to SITL.

## How a route gets flown

```
rs_planning (Python, GCS laptop)                     rs_core (C++)                           drone
  plan_coverage(area, drones, spacing)  ──Route──▶  RouteService.FollowRoute  ──▶  RouteRunner
  send_routes(gcs, routes)              gRPC        FleetCommander: policy,        one GUIDED goto
                                                    audit, geofence per waypoint   per leg ──▶ ArduCopter
                                                    ◀── Route* events, ListRoutes
```

The operator UI (the vehicle panel's *Plan route*) and `rsctl route start` send the same `FollowRoute` request with waypoints chosen by hand.

- **Planners** are pure Python functions: geometry and fleet in, a list of `Route` out. They do no I/O, so they are tested without a core or a simulator.
- **`rs_core` flies the route** (`RouteRunner`). It sends one GUIDED goto per waypoint. When the drone is within `acceptance_m` horizontally (default 2 m) and within `max(1.5 m, acceptance_m)` vertically, and has waited the waypoint's `hold_s`, it sends the next leg. After the last waypoint it does `on_end`: hold, RTL or land.
- **A route stops (`ABORTED`) when:**
  - the drone disarms or leaves GUIDED (pilot, failsafe, RTL);
  - the drone is removed;
  - a leg takes longer than `leg_timeout_s` (default 120 s; the core then sends hold);
  - the goto fails 5 times in a row;
  - the operator sends any movement command to that drone (goto, group goto, hold, RTL, land, takeoff, mode, disarm). **The operator always wins over a route.**
- **A drone flies one thing at a time.**
  - A drone with an unfinished delivery task cannot take a route.
  - A drone flying a route cannot take a delivery task.
  - A new route for the same drone replaces the old one.
- **Every step is an event** with correlation id `route-<id>`:
  - `RouteStarted`, `RouteWaypointReached`, `RoutePaused`, `RouteResumed`, `RouteCompleted`, `RouteAborted`;
  - plus one `GotoSent` per leg.
  - They appear in the UI event log, `events.db` and `core.jsonl`.

**Why the GCS sequences the legs** instead of uploading an AUTO mission: every leg goes through the same checks, logging and operator controls as a manual goto, and there is no second mission state on the flight controller to keep in sync. The cost is that a route needs the Wi-Fi link to progress. On link loss the drone stops at its current leg's target, and `FS_GCS` brings it home.

## Directory structure

| Path | What it holds | Change it when |
|---|---|---|
| `gcs/planning/rs_planning/route.py` | `Waypoint`, `Route`, `RouteEnd`, `PlanningError`: the value objects every planner returns. Validated in `__post_init__`. | Rarely: a field here is also a field in the proto. |
| `gcs/planning/rs_planning/coverage.py` | `plan_coverage`: lawnmower over a polygon, one equal-area strip per drone, lanes along the long axis. | Tuning or replacing the coverage pattern. |
| `gcs/planning/rs_planning/send.py` | `send_routes` (all or nothing: if one drone refuses, the routes already started are cancelled) and `to_proto`. `RouteApi` is the protocol it needs from the client. | Changing how routes are handed to the core. |
| `gcs/planning/rs_planning/__main__.py` | The CLI (`pixi run plan …`): reads `config/`, plans, prints, and sends with `--send`. | Adding a subcommand for a new planner. |
| `tests/planning/` | Unit tests: geometry checked with shapely in the local frame; a fake core for `send_routes`. | With every planner change. |
| `sim/run_routes.py` | The SITL check (`pixi run sim-routes`): two scouts, plan, send, pause/resume, all waypoints, RTL, disarm. | When flight behaviour changes. |
| `protocol/proto/rs/v1/routes.proto` | `RouteService`: FollowRoute, PauseRoute, ResumeRoute, CancelRoute, ListRoutes. | A new route option. This is a public API change: ask first. |
| `gcs/core/libs/app/include/rs/app/route_runner.hpp`, `src/route_runner.cpp` | `RouteRunner`: validation, leg sequencing, abort rules, events. | How a route is flown (arrival rule, timeouts, end actions). |
| `gcs/core/libs/app/test/route_runner_test.cpp` | GTest cases with a fake vehicle and a manual clock. | With every `RouteRunner` change. |
| `gcs/core/libs/app/src/commander.cpp` | `follow_route` / `pause_route` / `resume_route` / `cancel_route` (policy and audit), and the cancel-on-operator-command rule. | Policy for routes. |
| `gcs/core/libs/api/src/server.cpp` (`RouteSvc`) | Proto ↔ `RouteRequest` conversion. | With the proto. |
| `py/rsctl/client.py`, `py/rsctl/__main__.py` | `Gcs.follow_route`, `pause_route`, `resume_route`, `cancel_route`, `routes_list`; `rsctl route …`. | With the proto. |
| `gcs/ui/src/map.ts`, `src/main.ts` | Routes on the map (flown legs solid, the rest dashed, next waypoint ringed); Pause/Resume/Cancel in the vehicle panel. | Display only. The UI does not plan. |

`rs_planning` depends on `rs_common` (geo frames, config), `rsctl` (only in `send.py` and the CLI) and shapely. It runs on the GCS laptop, not on the drones, so it is not part of the slim `air` pixi environment.

## Try the existing planner

Plan without flying. The area defaults to the geofence in `config/policy.yaml`:

```bash
pixi run plan coverage --vehicles S1,S2 --spacing 40 --margin 20
```

```
S1    10 waypoints    1945 m  then rtl
S2    10 waypoints    1945 m  then rtl
```

Add `--json` to print every waypoint, or `--area LAT,LON` three or more times to plan over another polygon. To fly it, the drones must be airborne in GUIDED (for example `pixi run rsctl -y takeoff S1 30 --wait`), then:

```bash
pixi run plan coverage --vehicles S1,S2 --spacing 40 --margin 20 --send -y
```

`-y` confirms the intervention; it is needed in the `competition` profile. Then follow and control the routes:

```bash
pixi run rsctl route ls
```

```bash
pixi run rsctl route pause 1
```

A single hand-written route needs no planner. Put `--` before negative coordinates; altitude 0 or omitted means the drone's band:

```bash
pixi run rsctl -y route start S1 --end rtl -- -35.3630,149.1650 -35.3635,149.1655,25,3
```

## Add a planner

1. **Write a pure function** in a new module, for example `gcs/planning/rs_planning/orbit.py`. Take positions as `LatLon`, compute in a `LocalFrame` (east/north metres), and return `list[Route]`. Raise `PlanningError` for inputs you cannot plan. Leave altitude at 0 unless the pattern needs a specific one: the core then uses each drone's band, which keeps drones vertically separated.
2. **Keep within the core's limits**, or the core rejects the route:
   - 1–500 waypoints;
   - `hold_s` 0–600;
   - altitude at most `geofence.max_alt_m`;
   - every waypoint inside the geofence by at least `failsafe.fence_margin_m` (default 3 m), so plan with a margin.
3. **Test it** in `tests/planning/test_<name>.py`. Check the geometry in the local frame: waypoints inside the area, spacing, order, the start point. Add a parametrized test for each `PlanningError` case. Run:

   ```bash
   pixi run pytest tests/planning
   ```

4. **Add a CLI subcommand** in `__main__.py` next to `coverage`. It plans, calls `_print`, and with `--send` calls `send_routes`.
5. **Fly it in SITL.** Copy the planning part of `sim/run_routes.py`, or start a fleet and use the CLI (see the next section).
6. Run every check before you commit:

   ```bash
   pixi run test
   ```

   ```bash
   pixi run lint
   ```

   ```bash
   pixi run typecheck
   ```

## Test in SITL

The scripted check plans a 100 m × 100 m area north of the pad for S1 and S2 (25 m lanes) and flies it. It takes about 3 minutes:

```bash
RS_ARDUPILOT=/path/to/ardupilot pixi run sim-routes
```

It passes when:

- pausing S1 mid-leg stops it (held within 1.5 m for 3 s) and resume moves it on along the same route;
- both routes reach every waypoint;
- RTL brings both scouts home and they disarm.

Logs go to `runs/routes-<time>/`. Add `--keep` to leave the stack running and watch it in the UI (`pixi run ui`).

To try your own planner by hand, start a core and a SITL fleet (see [run-sitl.md](run-sitl.md)), take off the scouts, and use `pixi run plan … --send -y`.

## Change how routes are flown

`RouteRunner::tick` (5 Hz) holds the arrival and abort rules. Add a GTest case in `route_runner_test.cpp` for each behaviour change. The fixture gives you a fake vehicle whose telemetry you set directly (`put_s1_at`) and a manual clock (`sched.advance(200ms)`). Then:

```bash
pixi run test-cpp
```

Run `pixi run sim-routes` afterwards. The unit tests cannot catch how ArduCopter behaves in GUIDED, for example overshoot or the altitude settling at a waypoint.

## Not done yet

- **Starting routes from the UI.** The UI shows and controls routes, but planning runs from the CLI.
- **Route-aware deconfliction.** Only altitude bands separate drones on crossing routes. The deconfliction check of a manual goto is not applied to each leg.
- **Camera-driven spacing.** `--spacing` is set by hand. Derive it from the camera swath and side overlap once the real camera is in.
