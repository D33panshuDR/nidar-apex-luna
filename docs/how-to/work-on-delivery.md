# Work on delivery

This guide is for anyone changing how delivery drones drop medical kits: fitting kit-presence sensors, a different release mechanism (winch, companion-computer GPIO, smart hook), or a check that the drop zone is clear. It covers how a confirmed target becomes a released kit, where the code lives, the three hardware seams and their stubs, and how to test from unit tests to SITL.

**What flies today:** one flight-controller (FC) servo output per kit slot, no presence sensors (open loop, so a release is reported `RELEASED_UNCONFIRMED`), and no drop-zone check. Each seam has a stub you select in `config/air.yaml`. Every stub fails closed: the drone refuses tasks instead of flying a drop it cannot do.

## How a target becomes a delivered kit

```
GCS                                                         delivery drone companion computer (rs_air)
 rs_mission: target CONFIRMED
   choose_drop_point() (offset from the person, inside the safe area)
   pick_drone() (nearest ready drone with a kit and battery)
     ─▶ rs_core TargetService.DispatchDelivery
          ─▶ RS_DELIVERY_TASK (re-sent 1 Hz until answered) ─▶ DeliveryBehaviour.start()
                                                                 checks: free, kit usable, FC ready, drop-zone check up
                                                                 TAKEOFF ─▶ TRANSIT (cruise band) ─▶ DESCEND (drop alt)
                                                                 settle (position, altitude, speed) for settle_s
                                                                 DropZoneCheck.clear() ─ not clear: hold
                                                                 PayloadController.begin_release()
                                                                   write-ahead persist ─▶ ReleaseMechanism.release(slot)
                                                                   SlotSensors.present(slot) == False ─▶ CONFIRMED
                                                                 CLIMBING ─▶ RETURNING (RTL) ─▶ DONE
          ◀─ RS_DELIVERY_STATUS (phase, kits bitmask, reason) on every change and at 1 Hz
 board: task timeline, target DELIVERED
```

1. **Dispatch** (GCS). `rs_mission` picks a drop point `dispatch.offset_m` from the person and the nearest drone that reports a usable kit and enough battery. Automatic dispatch is off by default: the operator presses Dispatch in the UI.
2. **Accept or reject** (drone). `DeliveryBehaviour.start` rejects with a reason:
   - `BUSY`: another task is active;
   - `NO_KITS`: no usable slot;
   - `NOT_READY`: FC link, EKF, GPS fix or the drop-zone check is down.
3. **Fly.** GUIDED gotos: takeoff to the cruise altitude, transit, descend to the drop altitude.
4. **Settle and check.** The drone must hold within `arrive_tol_m`, `alt_tol_m` and `max_speed_mps` for `settle_s`. Then `DropZoneCheck.clear` must return True. Until it does, the drone holds. If it never clears, the DESCEND step timeout (`step_timeout_s`) aborts the task and the drone returns home.
5. **Release.** `PayloadController` saves the slot as fired before it moves anything (write-ahead), so a reboot never fires a slot twice. With feedback sensors, the slot must read empty within `release_confirm_s`, otherwise one retry, then `RELEASE_FAILED` and the slot is marked bad. Without sensors, the release is assumed after `release_confirm_s`.
6. **Return.** Climb back to cruise altitude, RTL, and report `DONE` once disarmed.

Any abort before the release sends the drone home. The FC's own failsafes (RTL or LAND) always win, and an operator HOLD pauses the task without aborting it.

## Directory structure

| Path | What it holds | Change it when |
|---|---|---|
| `uav/rs_air/delivery/sensors.py` | The `SlotSensors` protocol, `OpenLoopSensors`, `StubSlotSensors`. | **Fitting kit-presence sensors.** |
| `uav/rs_air/delivery/mechanism.py` | The `ReleaseMechanism` protocol, `ServoRelease`, `StubRelease`. | **Using a different release mechanism.** |
| `uav/rs_air/delivery/drop_zone.py` | The `DropZoneCheck` protocol, `NoDropZoneCheck`, `StubDropZoneCheck`. | **Adding a check below the drone before release.** |
| `uav/rs_air/delivery/hardware.py` | `DeliveryHardware` and `make_delivery_hardware` (picks each seam from `air.yaml`). | Selecting your driver. |
| `uav/rs_air/delivery/payload.py` | `PayloadController`: slot order, write-ahead, confirm, retry, bad slots. | Release rules. |
| `uav/rs_air/delivery/behaviour.py` | `DeliveryTask`, `DeliveryBehaviour` (the phase state machine). | Flight phases, settle rules, aborts. |
| `uav/rs_air/agent.py` | Decodes `RS_DELIVERY_TASK`, sends `RS_DELIVERY_STATUS`, sets the PAYLOAD health bit from `DeliveryBehaviour.ready`. | Rarely. |
| `uav/rs_air/__main__.py` | Builds the hardware for delivery drones (`make_delivery_hardware(cfg.delivery, vehicle.kits, fci)`). | Rarely. |
| `shared/py/rs_common/config.py` | `DeliveryConfig` (air.yaml), `KitSlot` (fleet.yaml), `DispatchPolicy` (mission.yaml). | A new setting. Document it in the tables below. |
| `shared/py/rs_common/protocol.py` | `DeliveryPhase`, `DeliveryReason` (wire values). | A new phase or reason: also update `protocol/mavlink/rs.xml`, the C++ core and [protocol.md](../reference/protocol.md). |
| `gcs/mission/rs_mission/dispatch.py` | `choose_drop_point`, `drop_offset`, `pick_drone`. | Where to drop and which drone goes. |
| `tests/air/test_delivery_hardware.py` | Servo mechanism, stubs, the factory, the PAYLOAD health bit. | With every seam change. |
| `tests/air/test_payload.py`, `test_delivery.py` | Release rules; the state machine through a fake FC, including the drop-zone hold. | With every payload or phase change. |
| `tests/mission/test_dispatch.py` | Drop point and drone choice. | With every dispatch change. |
| `sim/run_e2e.py` | SITL end to end: detection to released kit and RTL. | When the pipeline's behaviour changes. |

`rs_air` runs on the companion computer from the slim `air` pixi environment. Anything your driver imports must also be installed there, for `linux-aarch64` too.

## Settings

### `config/air.yaml`, `delivery:`

All optional. The defaults are in `rs_common/config.py`.

| Key | Default | Meaning |
|---|---|---|
| `kit_sensors` | `none` | `none` = open loop (no sensors); `stub` = placeholder driver (every slot unknown, no usable kits). |
| `release` | `servo` | `servo` = FC servo output per slot; `stub` = placeholder mechanism (never healthy, nothing fires). |
| `drop_zone_check` | `none` | `none` = always clear; `stub` = placeholder check (down, so the drone rejects tasks with `NOT_READY`). |
| `arrive_tol_m` | 1.5 | Horizontal distance to the drop point that counts as arrived and settled. |
| `alt_tol_m` | 0.7 | Altitude error allowed while settling. |
| `max_speed_mps` | 0.5 | Ground speed allowed while settling. |
| `settle_s` | 2.0 | How long the drone must be settled before the release. |
| `release_confirm_s` | 1.0 | Time for a slot to read empty (or, open loop, assumed released). Raise it for slow mechanisms. |
| `post_release_s` | 1.0 | Wait after the release before climbing. |
| `step_timeout_s` | 120 | Limit for each of takeoff, transit and descend (including a drop-zone hold). |
| `min_gps_fix` | 3 | Minimum GPS fix to accept a task (3 = 3D; 5 or 6 with RTK). |

### `config/fleet.yaml`, per delivery drone

`kits`: one entry per slot, `{slot: 0-7, servo_channel: 1-16, release_pwm, locked_pwm}`. `ServoRelease` uses these.

### `config/mission.yaml`, `dispatch:`

`auto`, `offset_m`, `drop_alt_m`, `expiry_s`, `min_battery_pct`. See the comments in `DispatchPolicy`.

## Add a kit-presence sensor

1. **Create a module**, for example `uav/rs_air/delivery/sensors_gpio.py`, with a class that has the same members as `SlotSensors`: `has_feedback` (True) and `present(slot) -> bool | None`.
   - **Fail closed.** Return None when the sensor cannot be read (driver error, wire off). Never return True on error: an unknown slot is not used. This was a real bug in v1.
   - **Be fast.** `present` is called several times per agent tick (20 Hz). Poll slow hardware in a thread and return the last reading.
   - **Debounce**, so a kit swinging on its way out does not read "present" again.
2. **Select it** in `make_delivery_hardware` (`hardware.py`): build your class where `kit_sensors` is `stub`, or add a new value to `DeliveryConfig.kit_sensors` and the settings table above.
3. **Test it** with a fake hardware reader: present, empty, read error (must give None).
4. **What changes in flight:** a release is now `CONFIRMED` when the slot reads empty, and a stuck kit is retried once, then reported `RELEASE_FAILED` with the slot marked bad. The `kits` bitmask in `RS_DELIVERY_STATUS` shows the real loaded slots.

## Add a release mechanism

1. **Create a module**, for example `uav/rs_air/delivery/mechanism_winch.py`, with `ok`, `release(slot)` and `lock(slot)` like `ReleaseMechanism`.
   - **Do not block.** Start the movement and return. `PayloadController` polls the sensors and calls `lock` after the release or before a retry.
   - **`ok` is False** while the mechanism cannot act (driver error, no power). Every slot then counts as unusable, so the drone rejects tasks (`NO_KITS`) and loses its PAYLOAD health bit.
   - **Slow mechanisms:** raise `release_confirm_s` to cover the whole lowering time.
2. **Select it** in `make_delivery_hardware`, where `release` is `stub`.
3. **Test it** with a fake output (GPIO pin, motor driver): `release` then `lock` produce the expected commands, and `ok` goes False on a driver error.
4. **Write-ahead stays in force:** the slot is marked fired before `release` is called. Do not add your own "already fired" state.

## Add a drop-zone check

1. **Create a module**, for example `uav/rs_air/delivery/drop_zone_camera.py`, with `ok` and `clear(fcs, drop) -> bool | None` like `DropZoneCheck`.
   - **True only when sure.** False or None holds the release. The step timeout ends a hold that never clears, so the drone never waits forever over a person.
   - **Be fast.** `clear` is called every tick (20 Hz) while the drone is settled. Run slow vision in a thread.
   - `fcs` gives the drone's position, altitude and attitude. `drop` is the planned drop point in local east/north metres.
2. **Select it** in `make_delivery_hardware`, where `drop_zone_check` is `stub`.
3. **Test it** with recorded inputs: clear, blocked, sensor error (must give None or False).

## Test it

| Level | Command | What it covers |
|---|---|---|
| Unit | `pixi run pytest tests/air tests/mission` | Seams and stubs, release rules, state machine, drop-zone hold, dispatch choice |
| Lint and types | `pixi run lint` and `pixi run typecheck` | Includes `uav/rs_air` |
| SITL end to end | `RS_ARDUPILOT=/path/to/ardupilot pixi run e2e` | Dispatch → transit → release (servo on SITL) → RTL (about 160 s) |
| Bench | See below | Your hardware with the real `rs_air` |

SITL drives the real servo path (`DO_SET_SERVO` on the simulated FC) with open-loop sensors. Sensor drivers, other mechanisms and drop-zone checks are tested on the bench and in the field ([field-experiments.md](field-experiments.md)).

**Bench check of a mechanism and sensors**, with **props off**:

1. Load kits, power the drone and the companion computer, and start `rs_air` for the delivery drone with your `air.yaml`.
2. Check the `rs_air` health line in the UI vehicle panel: "✓ payload". In `rsctl board`, bit `0x08` of `health` is set.
3. Sensors only: remove every kit by hand. Within a second the line shows "✗ payload".
4. Reload, then unplug the sensor or the mechanism: "✗ payload", and a dispatch to this drone is rejected (`NO_KITS` or `NOT_READY` in the task's reason).

## Not done yet

- **Real sensor driver, non-servo mechanism, drop-zone check.** All three are stubs.
- **Winch delivery** (lowering on a line instead of dropping) would need a longer RELEASING phase and a line-retract step.
- **Several tasks per sortie.** A drone takes one task, then returns home.
- **Fence-aware transit paths and peer yielding** from v1 are not ported.
