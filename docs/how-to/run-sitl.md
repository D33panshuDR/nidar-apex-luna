# Run the system in SITL

How to run the GCS and drones in ArduPilot SITL (software-in-the-loop simulation), either all at once or one piece at a time. It assumes you have done the install steps in the [README](../../README.md) and set `RS_ARDUPILOT` to an ArduPilot tree that contains `build/sitl/bin/arducopter`.

## Automated pipeline check

```bash
pixi run e2e
```

This takes about 3 minutes. It prints a timeline, ends with `PASS` or `FAIL`, and writes everything to `runs/e2e-<time>/`:

| File | Contents |
|---|---|
| `rs_core.out`, `core/<time>-sitl/core.jsonl`, `events.db`, `*.tlog` | GCS core log, events and MAVLink logs |
| `logs/air-S1.jsonl`, `logs/air-D1.jsonl` | `rs_air` logs, one per drone |
| `logs/mission.jsonl` | `rs_mission` decisions |
| `sitl/<callsign>/sitl.log` | ArduPilot output |

Options:

- `--manual`: the script dispatches the delivery itself instead of `rs_mission`'s automatic mode.
- `--keep`: leave everything running so you can attach the UI.
- `--scout S2 --delivery D3`: use other drones from `config/fleet.yaml`.

## Running the pieces by hand

Use one terminal per step.

1. Start the core:

   ```bash
   ./build/debug/apps/rs_core/rs_core --config config --profile sitl
   ```

2. Start the simulated drones. With `--via-air`, each SITL waits on TCP for its `rs_air`:

   ```bash
   pixi run sitl-fleet --only S1,D1 --via-air --workdir sim_runs/manual
   ```

3. Start one `rs_air` per drone. The URLs are in `sim_runs/manual/fleet.json`:

   ```bash
   pixi run air --callsign S1 --fc tcp:127.0.0.1:5760 --gcs 127.0.0.1:14551 --air-config sim/e2e
   ```

   ```bash
   pixi run air --callsign D1 --fc tcp:127.0.0.1:5770 --gcs 127.0.0.1:14561 --air-config sim/e2e
   ```

4. Start the mission service:

   ```bash
   pixi run mission
   ```

5. Start the UI (build it once with `pixi run ui-build`):

   ```bash
   pixi run ui
   ```

   In the UI:
   - Select S1 and take it off to 30 m.
   - Click the map near the simulated casualty, about 50 m north-east of the pad, and send the goto.
   - When target T1 turns **CONFIRMED** in *Targets & deliveries*, either press **Dispatch**, or tick **auto dispatch** before the target is confirmed.

Without `--via-air`, each SITL sends straight to `rs_core`. You can then fly the drones, but there is no `rs_air` and so no geotagging or delivery.

## Useful `rsctl` commands

For a MAVLink command line to one drone, see [use-the-mavlink-console.md](use-the-mavlink-console.md) (`pixi run rsctl console S1`).

```bash
pixi run rsctl board
```

```bash
pixi run rsctl diag D1
```

```bash
pixi run rsctl goto-group S1,D1 -35.3628 149.1655 --spacing 8
```

```bash
pixi run rsctl rtl S1,D1
```

```bash
pixi run rsctl add D6 16 delivery 14566 --band 29 --kit 0:9
```

```bash
pixi run rsctl events --follow
```

Next: [run a field experiment](field-experiments.md).
