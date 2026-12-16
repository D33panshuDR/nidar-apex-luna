# ADR 0006: LoRa also carries goto, target reports and delivery tasks, in slots of 400 ms

- Status: accepted
- Date: 2026-12-16
- Supersedes: the message set and the 8-byte limit of [ADR 0004](0004-lora-fixed-set.md), and the slot timing of [ADR 0005](0005-lora-star-topology.md)

## Context

- ADR 0004 limited LoRa to safety commands. Its consequence was that with only LoRa, the operator cannot run deliveries. The mission's core operation is survey → geotagged report → dispatch → drop, and it must keep going when Wi-Fi drops out over the field.
- The bench test on two TarangConnect-LN modules (SF8/BW125, 10 dBm) timed each frame from the serial write to the module's TX-done status:

  | Sealed frame | Time |
  |---|---|
  | 12 bytes | 240 ms |
  | 15 bytes | 255 ms |
  | 19 bytes | 272 ms |
  | 24 bytes | 288 ms |

  The 250 ms slot of ADR 0005 is shorter than any of these. It worked on the bench only because one drone was on the air.

## Decision

- **Five more frame types**, with bodies of at most 16 bytes (sealed: 20):

  | Frame | Direction | Carries |
  |---|---|---|
  | `TASK_STATUS` | drone → GCS | `RS_DELIVERY_STATUS` (task id, phase, reason, kits) |
  | `REPORT` | drone → GCS | `RS_TARGET_REPORT` (seq, track, position, sigma, confidence, observations, multiplicity, age) |
  | `GOTO` | GCS → drone | `SET_POSITION_TARGET_GLOBAL_INT` with altitude above home |
  | `TASK` | GCS → drone | `RS_DELIVERY_TASK`, start or abort |
  | `TARGET_ACK` | GCS → drone | `RS_TARGET_ACK` |

- **Positions are 16-bit signed decimetres** east and north of the mission origin: ±3276.7 m at 0.1 m. A value out of range is refused, never clamped, so the message stays on IP only.
- **The cruise altitude is not sent.** A drone flies a LoRa task at its own `band_m` from `fleet.yaml`, the altitude the GCS dispatches it at.
- **Task ids and report seqs above 65535 do not fit** and stay on IP only.
- **The drone answers a GOTO with an ACK** (command code 5). The goto has no `COMMAND_LONG` upstream, so the GCS shows that ACK as a `STATUSTEXT`, and the hub resends the GOTO up to 3 times until the ACK arrives.
- **Drone slot order:** ACK, ALERT, then a data frame (`TASK_STATUS` before `REPORT`) and status take turns. Status therefore still arrives every second cycle.
- **Delivery phases go out in order**, but a passing phase (`TAKEOFF`, `TRANSIT`, `DESCEND`, `RELEASING`, `CLIMBING`, `RETURNING`) still unsent is replaced by the next one. `RELEASED` lasts about 1 s on the drone, less than a data slot, and `rs_mission` marks the target delivered on it, so it must never be skipped.
- **GCS window order:** safety commands and task aborts first, then GOTO and TASK, then TARGET_ACK.
- **New timing defaults:**
  - `slot_ms` 400 and `window_ms` 1200 (the beacon plus 2 GCS frames). With 7 drones a cycle is 4.0 s.
  - `lora.link_down_after_s`, `health.vehicle_lost_lora_s` and the drone's `lora.beacon_timeout_s` go from 8 s to 12 s, three cycles.
  - While LoRa is a drone's only link, `MissionDesk` resends an unanswered task up to 30 times instead of 10.

## Alternatives considered

- **Keep ADR 0004's set.** Then a Wi-Fi dropout stops every delivery, which is the scenario the backup link exists for.
- **Tunnel the MAVLink messages.** `RS_TARGET_REPORT` alone is 40 bytes of payload. That is twice the airtime of a `REPORT` frame, and the gain is fields the GCS does not use.
- **12-bit positions in 2 m units, as in `STATUS_POS`.** 2 m is too coarse for a drop point.
- **Longer frames with relaying.** The firmware does not relay between nodes.

## Consequences

- With only LoRa the whole pipeline runs: a scout's report reaches `rs_mission`, the operator or auto-dispatch confirms it, the task reaches a delivery drone, and its phases come back.
- Status from each drone arrives every 4 s (8 s while it is also sending reports or task phases), against 2.5 s before. Health timeouts on LoRa are 12 s.
- A GCS frame waits up to one cycle, 4 s. A task with 30 resends at 1 s survives about 7 cycles.
- The shared vectors in `protocol/lora/vectors.json` cover the new frames, and both codecs check them.
