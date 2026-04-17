# FxUAV P900 Swarm – Safety Policies (Phase 1)

## Collision avoidance layers

| Layer | Where | Mechanism |
|---|---|---|
| A – Local | Onboard (vehicle agent) | Local hold on link loss; respects altitude band |
| B – Network | Collision Manager (GCS) | Altitude separation, sector ownership, launch queue, hold-on-conflict |
| C – Supervisor | Safety Engine (GCS) | Battery RTL, lost-node RTL, fleet-wide emergency commands |

## Altitude bands (Phase 1)

| Band | Min (m) | Max (m) | Assignment |
|---|---|---|---|
| LOW | 30 | 50 | First available |
| MID | 60 | 80 | Second |
| HIGH | 90 | 110 | Third |

- One drone per altitude band.
- Band assigned at launch-request time.
- 10 m buffer between bands (50 → 60, 80 → 90).

## Launch sequence rules

1. Drone requests launch → added to launch queue.
2. Spacing: minimum 5 s between successive launches.
3. Only the head of queue may ARM and TAKEOFF.
4. After TAKEOFF confirmed, slot released for next drone.

## Sector ownership

- Each drone is assigned a named sector (A, B, C …).
- Only one drone may own a sector at a time.
- Collision Manager enforces: conflict = HOLD issued to lower-priority drone.

## Failsafe thresholds

| Condition | Action |
|---|---|
| No heartbeat > 5 s | Stale alert to operator |
| No heartbeat > 15 s | LOST alert + Safety RTL |
| Battery < 20% | Warning alert to operator |
| Battery < 10% | Safety RTL command |
| Horizontal separation < 15 m (same altitude band) | HOLD to lower-priority drone |
| GCS link loss (onboard) > 10 s | Local HOLD |
| GCS link loss (onboard) > 30 s | Local RTL |

## Command idempotency rules

- RTL issued only once per "lost" or "low battery" event (reset on recovery).
- Emergency hold has a 5 s cooldown per drone.
- Broadcast commands are sent without ACK requirement to protect radio bandwidth.
- Retries (max 3, 3 s timeout) apply to unicast ack-required messages only.
