# Use the MAVLink console

This guide is for anyone who needs to send one drone a MAVLink command by hand, read a parameter, or look at the raw messages a drone sends, the way the MAVProxy command line works. The console is in the GCS **Console** tab and in `rsctl console`.

**Design in one line:** the console sends one text line to `rs_core` (`ConsoleService.Run`). `rs_core` parses it, runs it through the same `FleetCommander` path as the buttons, and streams the results back. Policy checks, the audit log and confirmation rules therefore apply to console commands too.

## Quick start

With `rs_core` running (`pixi run core`) and a drone connected, for example one SITL drone (`pixi run sitl-fleet --only S1`):

```bash
pixi run rsctl console S1
```

```
S1> mode GUIDED
20:03:19 ..    sent (cli-5334eae3004a)
20:03:19 ..    DO_SET_MODE ACCEPTED (1 tries, 4 ms)
20:03:19 ok    S1 set_mode GUIDED done
S1> watch ATTITUDE --rate 2
...
```

- **Ctrl-C** stops a running command (needed for `watch`).
- **Ctrl-D** or `exit` leaves the console.
- **Up/Down** recall earlier commands.

To run lines from a script, use `-c` once per line. The lines run in order, and the first failure stops the run:

```bash
pixi run rsctl console S1 -c "mode GUIDED" -c "arm" -c "takeoff 10"
```

The exit code is 0 when every line succeeded and 3 when a line was refused or failed.

In the GCS, open the **Console** tab, pick the drone, and type in the box at the bottom. The **Stop** button (or Esc) stops a running command.

## Commands

Commands and names are not case-sensitive. Type `help` for this list in the console.

| Command | What it does | Needs |
|---|---|---|
| `arm [force]`, `disarm [force]` | Arm or disarm. `force` skips the autopilot's pre-arm checks. | |
| `mode <NAME>` | Set an ArduCopter mode, such as GUIDED, LOITER, RTL, LAND or BRAKE. | |
| `takeoff <altitude_m>` | GUIDED, then arm, then take off to 1–1000 m, checked against the fence ceiling. | |
| `hold`, `rtl`, `land` | Brake and hold, return to launch, or land where the drone is. These end a running waypoint route. | |
| `servo <channel> <pwm>` | Set a servo output: channel 1–16, pwm 800–2200. | |
| `param get <NAME>` | Read a parameter. | |
| `param set <NAME> <value>` | Write a parameter. The core reads it back to check the write. | |
| `long <MAV_CMD> [p1 ... p7]` | Send any `COMMAND_LONG`, by name (`DO_SET_SERVO`, `MAV_CMD_DO_SET_SERVO`) or number (`183`), and show the `COMMAND_ACK`. Missing params are 0. | dev profile |
| `request <MESSAGE>` | Ask for one message now (`MAV_CMD_REQUEST_MESSAGE`) and print it. | dev profile |
| `rate <MESSAGE> <hz>` | Set how often the drone sends a message (`MAV_CMD_SET_MESSAGE_INTERVAL`). 0 stops it. | dev profile |
| `watch [MESSAGE ...] [--rate N] [--for S]` | Print incoming messages from the drone, decoded field by field: all types if none are named, at most N lines per second per type (default 2, range 0.1–50), for S seconds or until stopped. | |
| `help` | The command list. | |

"dev profile" means a profile with `dev_service: true`, which is `dev` or `sitl`. In the `competition` profile these commands are refused with `DENIED`, because a raw `MAV_CMD` bypasses the typed checks (fence, deconfliction, mode rules) that the other commands get.

### Things to know

- **Confirmation.** In the `competition` profile, the UI asks before any command that acts on the drone. `rsctl` sends `confirmed` only with `--yes`, for example `pixi run rsctl --yes console S1`. `help`, `watch` and `param get` never ask.
- **Audit.** Every command is recorded in `events.db` and `core.jsonl` with the actor `<you> (console)` and a correlation id, the same way as for the buttons.
- **Routes.** `hold`, `rtl`, `land` and `takeoff` end the drone's waypoint route. `long`, `request` and `rate` do not, so a `long` that moves the drone competes with a running route. Cancel the route first.
- **Parameter names follow the firmware.** Newer ArduCopter versions renamed some parameters, for example `RTL_ALT` to `RTL_ALT_M` and `WPNAV_SPEED` to `WP_SPD`. An unknown name times out after about 6 s with `no PARAM_VALUE from vehicle`.
- **A slow reader loses lines, not the link.** `watch` keeps at most 500 lines waiting for a client. If the client falls behind, the oldest lines are dropped and the console says how many. The UI keeps the last 2000 lines on screen.
- **Final result.** A command ends with one `ok` or `error` line. A command that has no final result after 60 s ends with a `TIMEOUT` error. It may still complete; check the event log.

## Where the code lives

| Path | What it holds | Change it when |
|---|---|---|
| `gcs/core/libs/app/src/console.cpp`, `include/rs/app/console.hpp` | The grammar: `parse(line)` turns a line into a validated `Command`. `help_text()`. | **Adding a command.** Add it to `parse`, `help_text`, the tests and the table above. |
| `gcs/core/libs/api/src/server.cpp` (`ConsoleSvc`) | Runs a `Command`: calls `FleetCommander`, then follows the command's events by correlation id until the final `OperationResult` or `CommandResult`. `watch` subscribes to the drone's inbound MAVLink. | How results are reported. |
| `gcs/core/libs/mavlink/src/util.cpp` | `command_by_name`, `command_full_name`, `to_text` (decodes any message in the dialect to `NAME {field: value, ...}`). | How messages are printed. |
| `tools/gen_mav_cmd_names.py` | Generates the `MAV_CMD` name table from the dialect XML at build time. | Rarely. |
| `protocol/proto/rs/v1/console.proto` | `ConsoleService.Run(ConsoleRequest) returns (stream ConsoleOutput)`. | A new field. This is a public API change: ask first. |
| `py/rsctl/console.py` | `rsctl console`: the interactive loop, `-c`, Ctrl-C. | The CLI. |
| `gcs/ui/src-tauri/src/console.rs`, `lib.rs` (`console_run`, `console_stop`) | UI backend: input checks, one gRPC stream per run, output over a Tauri `Channel`. | The UI's connection to the core. |
| `gcs/ui/src/console.ts` | The Console tab: drone picker, output log, history, Stop. | The UI. |

## Tests

| Command | Covers |
|---|---|
| `pixi run test` | The grammar (`rs_app_test`, `ConsoleParse.*`). The service against a fake UDP drone (`rs_api_test`, `ConsoleApiTest.*`): help, errors, the dev-only rule, `long` with its ACK, `request` when the reply comes before the ACK, `watch` and its rate limit. Message decoding (`rs_mavlink_test`). `rsctl console` (`tests/test_rsctl_console.py`). |
| `pixi run ui-test` | The UI backend's input checks, output mapping and Stop (`console::tests`). |
