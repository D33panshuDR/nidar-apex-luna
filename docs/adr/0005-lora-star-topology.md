# ADR 0005: LoRa runs as a star with GCS-timed slots

- Status: accepted
- Date: 2026-12-16

## Context

ADR 0004 fixes what LoRa carries. This ADR decides how the radios share the air.

- The modules are TarangConnect-LN running LoRaNET firmware, driven through `tarang_core` (`third_party/tarang/`). The firmware has two roles:
  - a **ROOT** can address any node by its 8-byte EUI, or broadcast;
  - a **SLAVE** sends only to its root.
  There is no relaying between nodes.
- All seven drones share one channel. LoRa frames take tens to hundreds of milliseconds on air, so two drones that transmit at once lose both frames.
- The GCS must still reach every drone while Wi-Fi is down.

## Decision

- **Star topology.** The GCS module is the ROOT. Each drone module is a SLAVE on the same PAN ID, channel and data rate.
- **GCS-timed slots (TDMA, time-division multiple access).** Every cycle starts with a GCS beacon, broadcast:
  `| beacon + up to window_ms/slot_ms - 1 GCS commands (window_ms) | slot 0 | slot 1 | ... | slot n-1 |`
  - Each drone sends at most one frame, in its own slot, timed from the beacon it heard. The priority is ACK, then ALERT, then status.
  - A drone sends nothing unless it has heard a beacon in the last `beacon_timeout_s` (8 s).
  - The slot is `lora_slot` in `fleet.yaml`; otherwise it is the drone's index in the fleet sorted by sysid.
  - Defaults: `slot_ms` 250 and `window_ms` 750. With 7 drones a cycle is 2.5 s.
- **No module-level ACKs** (`confirm` off). Each command carries a `cmd_id`, and the drone answers with an ACK frame.
  - `CommandService` retries as it does over IP.
  - The hub replaces a queued command of the same kind with its retry, and drops commands older than two cycles.
- **Fleet-wide commands are sent once.** When every attached drone has the same command queued, the hub broadcasts it once with target 0.
- **Every frame is authenticated** with HMAC-SHA256 truncated to 4 bytes, using a shared key from the environment (`RS_LORA_KEY`). An 8-bit counter per sender rejects replays.

## Alternatives considered

- **Mesh, or drone-to-drone relaying.** The firmware cannot do it.
- **Unslotted ALOHA (send whenever ready).** With 7 drones and frames of about 100 ms, collisions would eat most status frames exactly when the link matters.
- **Module confirm (firmware ACKs).** Each ACK takes airtime and gives only "a frame arrived", not "the autopilot accepted RTL".
- **Unicast beacons to each drone.** These cost n frames per cycle instead of one.

## Consequences

- Status from each drone arrives once per cycle (about 2.5 s with 7 drones). The GCS therefore uses longer timeouts while LoRa is the only link: `lora.link_down_after_s` and `health.vehicle_lost_lora_s`, both 8 s.
- A command waits at most one cycle for the next window.
- Without beacons, the drones fall silent and stop relaying the GCS heartbeat, so ArduPilot's own `FS_GCS` takes over. This is the intended behaviour when the GCS is gone.
- A drone without a free slot (`slot >= n_slots` in the beacon) stays silent and logs an error. All slots are fixed when `rs_core` starts.
