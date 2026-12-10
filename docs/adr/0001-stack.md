# ADR 0001: C++ core from v2, Python mission and UAV logic from v1

- Status: accepted
- Date: 2026-12-10

## Context

There were two partial implementations:

- `rescueswarm` (v1, Python): planner, geotagging, target fusion, delivery state machine, payload control. It had a single-file HTML UI and a custom wire protocol.
- `rescueswarm-v2`: a C++ GCS core (comms, vehicle commands, failsafes, fault injection, gRPC, 97 tests) and a Tauri UI. It had no survey or delivery logic, and its fleet was fixed at startup.

## Decision

- Keep v2's C++ core, gRPC API and Tauri UI as the GCS.
- Port v1's domain logic to Python:
  - `rs_air` on the drones;
  - `rs_mission` on the GCS, as a gRPC client of the core.
- Move both old trees to `../legacy/`, read-only.

## Alternatives considered

- **All Python (v1).** This would mean rewriting v2's comms, failsafe and test harness, and v1's UI was not good enough to keep.
- **All C++.** This would mean re-porting fusion and delivery logic that changes often during experiments, where Python iterates faster.

## Consequences

- There are two languages on the GCS. The boundary is the `rs.v1` gRPC API, so mission logic can be restarted or replaced without touching the links.
- Wire constants exist in both C++ and Python. Round-trip tests on both sides keep them in step (see [protocol](../reference/protocol.md)).
