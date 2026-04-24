# FxUAV P900 Wire Protocol

## Schema version

Every message carries `schema_version` (currently `"2.0"`).
If a GCS or drone receives a message with a different version it should log a warning
and attempt to continue — new fields are always additive, never removed without a version bump.

---

## Frame format (serial wire)

All messages are JSON-encoded and wrapped in a lightweight frame before being written
to the P900 serial port.

```
┌────────┬────────┬────────────┬─────────────┬──────────┐
│ 0xFA   │ 0xAA   │ LEN_HI     │ LEN_LO      │ PAYLOAD… │ … CHECKSUM │
│ magic0 │ magic1 │ uint16 BE  │ (N bytes)   │ XOR byte │
└────────┴────────┴────────────┴─────────────┴──────────┘
```

| Field    | Size   | Value                                  |
|----------|--------|----------------------------------------|
| MAGIC    | 2 B    | `0xFA 0xAA` — frame start marker       |
| LENGTH   | 2 B    | Big-endian uint16, byte count of JSON  |
| PAYLOAD  | N B    | UTF-8 JSON of `message.to_dict()`      |
| CHECKSUM | 1 B    | XOR of every byte in PAYLOAD           |

Corrupt frames (bad checksum) are silently discarded.
The ACK/retry layer recovers any important dropped messages.

---

## Base message fields

Every message on the mesh contains these fields:

| Field            | Type    | Notes                                          |
|------------------|---------|------------------------------------------------|
| `schema_version` | str     | Protocol version, e.g. `"2.0"`                |
| `msg_id`         | str     | UUID4 — unique per message, used for idempotency |
| `msg_class`      | str     | See message classes below                      |
| `source_id`      | str     | Sender node ID, e.g. `"DRONE-001"`, `"GCS-001"` |
| `target_id`      | str?    | Recipient node ID; `null` means broadcast      |
| `broadcast`      | bool    | True → sent to all nodes                       |
| `timestamp`      | float   | UTC Unix timestamp at creation                 |
| `priority`       | int     | 0=EMERGENCY … 4=DIAGNOSTICS                    |
| `ttl`            | float   | Seconds until message expires (receiver drops) |
| `ack_required`   | bool    | True → sender expects MissionAckMessage back   |
| `sequence`       | int     | Monotonic per source, used for idempotency     |

---

## Priority classes

| Value | Name               | Used for                                  |
|-------|--------------------|-------------------------------------------|
| 0     | EMERGENCY          | Safety overrides, conflict warnings       |
| 1     | CONTROL            | Heartbeats, role changes, formation cmds  |
| 2     | MISSION            | Mission commands, ACKs, path reservations |
| 3     | TELEMETRY_SUMMARY  | Telemetry summaries                       |
| 4     | DIAGNOSTICS        | Event logs, topology updates              |

The transport adapter priority-queues outbound messages.
EMERGENCY and CONTROL always send before TELEMETRY or DIAGNOSTICS.

---

## Message classes

### heartbeat
Direction: drone → GCS, 1 Hz

| Field          | Type  | Notes                    |
|----------------|-------|--------------------------|
| `mode`         | str   | DroneMode enum value     |
| `role`         | str   | DroneRole enum value     |
| `battery_pct`  | float | 0–100                    |
| `altitude_m`   | float | AGL metres               |
| `lat`, `lon`   | float | WGS-84 decimal degrees   |
| `rssi`         | int?  | dBm, from P900 RSSI pin  |
| `link_quality` | float?| 0.0–1.0                  |

TTL: 3.0 s. Not ACK-required.

---

### telemetry_summary
Direction: drone → GCS, 0.5 Hz

All heartbeat fields plus:

| Field              | Type  | Notes                                  |
|--------------------|-------|----------------------------------------|
| `heading_deg`      | float | 0–360                                  |
| `ground_speed_ms`  | float | m/s                                    |
| `altitude_band`    | str   | LOW / MID / HIGH / NONE                |
| `mission_leg`      | int?  | Current waypoint index                 |
| `intent_state`     | str   | nominal / ascending / holding / …      |
| `protected_sector` | str?  | Sector ID this drone owns              |
| `immediate_hazard` | bool  | True if local sensor sees hazard       |

TTL: 10.0 s.

---

### mission_command
Direction: GCS → drone

| Field       | Type   | Notes                                                    |
|-------------|--------|----------------------------------------------------------|
| `command`   | str    | arm / disarm / takeoff / land / rtl / hold / resume /    |
|             |        | abort / pause / upload_mission / goto_waypoint           |
| `params`    | dict   | Command-specific, e.g. `{"altitude_m": 40}`              |
| `mission_id`| str?   | For upload_mission                                       |
| `waypoints` | list?  | List of `{seq, lat, lon, alt_m}` for upload_mission      |

ACK-required. TTL: 30 s.

---

### mission_ack
Direction: drone → GCS

| Field            | Type  | Notes                  |
|------------------|-------|------------------------|
| `ack_for_msg_id` | str   | msg_id of the command  |
| `accepted`       | bool  | True = command accepted|
| `reason`         | str?  | Rejection reason       |

---

### safety_override
Direction: GCS → drone (highest priority)

| Field       | Type | Notes                                           |
|-------------|------|-------------------------------------------------|
| `action`    | str  | emergency_hold / rtl / land / disarm            |
| `reason`    | str  | Human-readable reason                           |
| `issued_by` | str  | operator / safety_engine / collision_manager    |

Priority: EMERGENCY. ACK-required. TTL: 10 s.

---

### role_change
Direction: GCS → drone

| Field      | Type | Notes                                |
|------------|------|--------------------------------------|
| `new_role` | str  | leader / follower / relay / reserve  |
| `reason`   | str? | Optional explanation                 |

ACK-required.

---

### conflict_warning
Direction: GCS → drone / UI

| Field                  | Type | Notes                               |
|------------------------|------|-------------------------------------|
| `conflict_type`        | str  | altitude / sector / proximity / launch_queue |
| `conflicting_drone_id` | str? | The other drone involved            |
| `recommended_action`   | str  | hold / ascend / descend / vacate_sector |
| `severity`             | str  | warning / critical                  |

Priority: EMERGENCY. TTL: 5 s.

---

### formation_command (Phase 2)
Direction: GCS → all drones (broadcast)

| Field             | Type   | Notes                                      |
|-------------------|--------|--------------------------------------------|
| `formation_type`  | str    | spread / leader_follow / relay_chain       |
| `leader_id`       | str    | Drone that leads the formation             |
| `relay_id`        | str?   | Drone acting as radio relay                |
| `offsets`         | list   | `[{drone_id, lat_offset_m, lon_offset_m, alt_offset_m}]` |

ACK-required.

---

### intent_broadcast (Phase 2)
Direction: leader drone → GCS → followers (via relay)

| Field             | Type  | Notes                             |
|-------------------|-------|-----------------------------------|
| `current_sector`  | str   | Sector the leader is in           |
| `next_sector`     | str?  | Where the leader is heading       |
| `altitude_band`   | str   | Leader's current band             |
| `planned_heading` | float | Degrees                           |
| `planned_speed_ms`| float | m/s                               |
| `time_window_s`   | float | Intent validity (default 30 s)    |

Rate: 0.2 Hz. Not ACK-required (high-frequency, lossy OK).

---

### path_reservation (Phase 2)
Direction: drone → GCS CollisionManager

| Field           | Type  | Notes                              |
|-----------------|-------|------------------------------------|
| `corridor_id`   | str   | Unique per drone per mission leg   |
| `center_lat/lon`| float | Corridor centre                    |
| `radius_m`      | float | Horizontal exclusion radius (30 m) |
| `altitude_band` | str   | Band this corridor is in           |
| `duration_s`    | float | How long the corridor is needed    |
| `action`        | str   | reserve / release                  |

---

## Idempotency

Receivers must track `msg_id` of recently processed messages and discard duplicates.
The VehicleAgent keeps a bounded set of the last 500 processed `msg_id`s.
All state-changing commands (arm, takeoff, rtl, role_change, …) are idempotent by design:
applying them twice must not produce a different outcome than applying them once.
