# ADR 0004: LoRa carries only a fixed message set and a heartbeat

- Status: accepted (not built yet)
- Date: 2026-12-10

## Context

LoRa is the backup link for when Wi-Fi is lost. Its airtime allows only a few short frames per second across the whole fleet. Earlier designs (`ip_lora_gcs_architecture/`) tunnelled MAVLink or mirrored telemetry over LoRa.

## Decision

- LoRa carries only:
  - a compact heartbeat each way;
  - a fixed set of safety commands (`RTL`, `HOLD`, `LAND`, `RESUME`, `RTL_ALL`, `LAND_ALL`);
  - acks and alerts.
- Every frame is 8 bytes or fewer, plus a 4-byte MAC.
- While LoRa heartbeats are fresh, `rs_air` relays the GCS heartbeat to the FC so ArduPilot's GCS failsafe does not fire.

## Alternatives considered

- **MAVLink over LoRa.** Too large for the airtime budget with 7 drones.
- **No backup link.** Then losing Wi-Fi leaves only the FC's own failsafe, with no operator control at all.

## Consequences

- With only LoRa, the operator can bring drones home or stop them, but cannot run deliveries.
- The codec has shared test vectors for C++ and Python.
