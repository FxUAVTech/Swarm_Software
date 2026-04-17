# FxUAV P900 Swarm – Protocol Notes (Phase 1)

## Message format

Every message carries the following mandatory fields:

| Field | Type | Purpose |
|---|---|---|
| `msg_id` | UUID str | Globally unique; used for idempotency and ack tracking |
| `msg_class` | str | Discriminator for deserialization |
| `source_id` | str | Originating node (e.g. `DRONE-001`, `GCS-001`) |
| `target_id` | str or null | Destination node; null when `broadcast=True` |
| `broadcast` | bool | True = all nodes receive |
| `timestamp` | float | UTC Unix timestamp at creation |
| `priority` | int | 0=EMERGENCY … 4=DIAGNOSTICS |
| `ttl` | float | Seconds; receivers discard expired messages |
| `ack_required` | bool | Transport adapter tracks acknowledgement |
| `sequence` | int | Monotonic per source; used for duplicate detection |

## Message classes

| Class | Direction | Priority | ACK |
|---|---|---|---|
| `heartbeat` | Drone → GCS | CONTROL | No |
| `telemetry_summary` | Drone → GCS | TELEMETRY_SUMMARY | No |
| `mission_command` | GCS → Drone | MISSION | Yes |
| `mission_ack` | Drone → GCS | MISSION | No |
| `role_change` | GCS → Drone | CONTROL | Yes |
| `conflict_warning` | GCS → Drone | EMERGENCY | No |
| `safety_override` | GCS → Drone | EMERGENCY | Yes |
| `event_log` | Any | DIAGNOSTICS | No |
| `topology_update` | GCS → UI | DIAGNOSTICS | No |

## Priority levels

```
0 EMERGENCY       – collision warnings, safety overrides
1 CONTROL         – heartbeats, role changes
2 MISSION         – mission commands and acks
3 TELEMETRY_SUMMARY – compact periodic state
4 DIAGNOSTICS     – event logs, topology (droppable under congestion)
```

## Idempotency rules

- `mission_command` messages include `sequence` and are deduplicated by `msg_id` on the vehicle side.
- Safety commands (`emergency_hold`, `rtl`, `land`) are deduplicated by the safety engine to prevent repeated mode transitions.
- Broadcast commands (`hold_all`, `rtl_all`, `land_all`) do not require ACK to avoid flooding the mesh.

## Rate limits (Phase 1)

| Message | Rate |
|---|---|
| Heartbeat | 1 Hz |
| Telemetry summary | 0.5 Hz |
| Topology update | 0.2 Hz (every 5s) |
| Conflict warning | On detection event only |
| Safety override | On detection event, with cooldown |
