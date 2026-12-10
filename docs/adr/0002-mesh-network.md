# ADR 0002: The UniFi mesh is a flat IP network with static addresses

- Status: accepted
- Date: 2026-12-10

## Context

The drones and the GCS share a Wi-Fi network created by a Ubiquiti UniFi AC mesh. Drones roam between access points as they fly.

## Decision

- Treat the mesh as one flat IP network.
- Give every companion computer and the GCS a static IP.
- Give each drone its own UDP port on the GCS (`udp_port` in `fleet.yaml`). `rs_core` learns the drone's address from its first datagram.
- Make roaming and link problems visible per drone rather than managing them in code:
  - the diagnostics panel (remote address, packet and byte counts, heartbeat age, loss and round-trip time, `rs_air` health, plain-language hints);
  - the "discovered systems" list.

## Alternatives considered

- **Topology-aware routing, or per-AP (access point) configuration.** The mesh already roams transparently at layer 2, so this adds complexity for no gain.
- **Multicast discovery.** Unreliable on many mesh setups, and not needed with static IPs.

## Consequences

- A drone whose address changes still works, because the core relearns the remote from the next datagram.
- Two drones configured with the same port show up as "unexpected sysids" in diagnostics.
