# FxUAV Safety Policy

## Layered model

```
Layer A  –  Onboard (VehicleAgent / MAVLink bridge)
             Fast local response, no network needed.

Layer B  –  Networked deconfliction (CollisionManager)
             Compact swarm messages, altitude/sector/corridor separation.

Layer C  –  Supervisor (SafetyEngine)
             Fleet-wide failsafe rules, operator-visible alerts.
```

---

## Layer A — Onboard (per drone)

Implemented in `vehicle_agent/agent.py` (sim) and `vehicle_agent/mavlink_agent.py` (real).

| Condition                         | Action      | Timeout     |
|-----------------------------------|-------------|-------------|
| No GCS message received           | LOITER/HOLD | 10 s        |
| No GCS message received (extended)| RTL         | 30 s        |
| GCS contact re-established        | Resume      | immediately |

These rules fire even if the radio link is completely down.
They are NOT configurable remotely — they are baked into the companion computer.

---

## Layer B — CollisionManager rules

### Altitude separation
- Each drone is assigned an exclusive altitude band (LOW / MID / HIGH).
- LOW: 30–50 m AGL, MID: 60–80 m, HIGH: 90–110 m (configurable in config.yaml).
- If two drones occupy the same band within 60 m horizontal distance → conflict.
- Response: ConflictWarningMessage + SafetyOverrideMessage (HOLD) to lower-priority drone.

### Sector ownership
- Each sector is owned by one drone at a time.
- A drone attempting to enter an occupied sector → conflict.
- Response: ConflictWarningMessage to the intruder.

### Proximity
- Horizontal separation < 15 m AND altitude separation < 5 m → critical conflict.
- Response: HOLD to both drones.

### Launch queue
- Only one drone may arm/takeoff at a time (configurable spacing: 5 s default).
- Subsequent drones queue and are given their position.

### Corridor reservation (Phase 2)
- Before entering a new leg, a drone sends PathReservationMessage.
- CollisionManager checks circle-circle overlap with existing corridors.
- Overlap → RerouteSuggestionMessage to operator and to drone (auto-accepted after `auto_accept_after_s`).

---

## Layer C — SafetyEngine rules

### Rule 1: Low battery warning
- Threshold: `safety.low_battery_warn_pct` (default 20 %)
- Action: Warning alert to UI. No command sent.
- Idempotent: warning is sent once per drone, reset when battery recovers.

### Rule 2: Critical battery RTL
- Threshold: `safety.low_battery_rtl_pct` (default 10 %)
- Action: SafetyOverrideMessage `action=rtl` to the drone.
- Idempotent: RTL is sent at most once per drone per session (until battery recovers).

### Rule 3: Drone lost → RTL
- Trigger: fleet manager publishes `drone_lost` event (no heartbeat > `fleet.lost_timeout_s`).
- Action: SafetyOverrideMessage `action=rtl`.
- Idempotent: RTL sent at most once per drone.

### Rule 4: Degraded network hold (Phase 2)
- Trigger: ≥ 50 % of airborne fleet is `is_lost` or `is_stale`.
- Action: `issue_hold` for all remaining live drones.
- Cooldown: 5 s before re-evaluation (`_COMMAND_COOLDOWN_S`).

### Rule 5: Command cooldown
- `issue_hold` for the same drone is suppressed if re-issued within 5 s.
- `_ensure_rtl` is idempotent — uses `_rtl_issued` set.

---

## Emergency operator commands

| Endpoint                       | Action                                      |
|--------------------------------|---------------------------------------------|
| `POST /api/emergency/hold_all` | Broadcast `emergency_hold` to all drones    |
| `POST /api/emergency/rtl_all`  | Broadcast `rtl` to all drones               |
| `POST /api/emergency/land_all` | Broadcast `land` to all drones              |

All three are broadcast SafetyOverrideMessages with `priority=EMERGENCY`.

---

## Safety message priorities

Safety messages always use `priority=EMERGENCY (0)`.
The transport adapter sends EMERGENCY messages before any other queued message.
This means an RTL command will not be delayed by queued telemetry.

---

## What safety does NOT do

- Safety does NOT prevent the operator from issuing unsafe commands manually.
  The operator is the final authority.
- Safety does NOT attempt to resolve collisions using sensor data.
  That is Layer A's job on the vehicle.
- Safety does NOT retry RTL indefinitely.
  After `ack_retry_count` retries (default 3) it logs the failure and moves on.
  A lost drone cannot be safely commanded anyway.
