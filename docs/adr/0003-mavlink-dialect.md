# ADR 0003: Mission messages are a custom MAVLink dialect

- Status: accepted
- Date: 2026-12-10

## Context

v1 used its own wire protocol (SwarmLink) next to MAVLink. That meant two parsers, two link-health models and two routing paths on every drone.

## Decision

- Carry all mission messages (`RS_*`, ids 52500+) in a MAVLink dialect, `protocol/mavlink/message_definitions/rescueswarm.xml`.
- Send them over the same link as ArduPilot traffic:
  - **field:** through `mavlink-router` on the companion computer;
  - **SITL:** through `rs_air`'s bridge mode.
- Drop SwarmLink.

## Alternatives considered

- **Keep SwarmLink.** Two stacks to maintain, and no tooling support (MAVProxy, tlogs, Wireshark).
- **Mission messages over gRPC or HTTP to the drones.** That adds a second connection per drone that can fail independently of MAVLink.

## Consequences

- One link per drone carries telemetry, commands and mission messages, and all of it lands in the tlog.
- The core ignores telemetry from non-autopilot components, so companion messages cannot be mistaken for FC state.
- Retries are done by the application: reports are retried until acked, and tasks are re-sent until the drone answers.
