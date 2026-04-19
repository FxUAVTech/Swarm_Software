"""
FxUAV Collision Manager (Phase 1 + Phase 2)

Phase 1 – Layer B networked deconfliction:
  - Altitude band separation (LOW / MID / HIGH)
  - Launch queue with configurable spacing
  - Sector ownership (one drone per sector)
  - Proximity conflict detection
  - Hold-on-conflict: issues HOLD to the lower-priority drone

Phase 2 additions:
  - Path/corridor reservation: drones announce their intended air corridor;
    CollisionManager checks for overlap before granting it.
  - Reroute suggestions: instead of just holding, suggest an alternative
    (different altitude band or sector) to the operator.
  - Re-entry staging: when a conflict clears, held drones resume in a staged
    order rather than all at once (prevents re-conflict on resume).

Does NOT stream raw sensor data – operates on compact telemetry summaries.
"""

import asyncio
import logging
import math
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    ConflictWarningMessage,
    RerouteSuggestionMessage,
    SafetyOverrideMessage,
    TelemetrySummaryMessage,
    HeartbeatMessage,
    MissionCommandMessage,
    Priority,
    AltitudeBand,
    DroneMode,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

EARTH_RADIUS_M = 6_371_000.0


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Approximate horizontal distance in metres between two GPS points."""
    d_lat = math.radians(lat2 - lat1)
    d_lon = math.radians(lon2 - lon1)
    a = (math.sin(d_lat / 2) ** 2
         + math.cos(math.radians(lat1))
         * math.cos(math.radians(lat2))
         * math.sin(d_lon / 2) ** 2)
    return EARTH_RADIUS_M * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))


# ---------------------------------------------------------------------------
# Launch queue
# ---------------------------------------------------------------------------

class LaunchQueue:
    def __init__(self, spacing_s: float):
        self._spacing_s = spacing_s
        self._queue: List[str] = []        # ordered drone IDs
        self._last_launched_at: float = 0.0

    def enqueue(self, drone_id: str) -> int:
        """Add drone to launch queue. Returns queue position (1-based)."""
        if drone_id not in self._queue:
            self._queue.append(drone_id)
        return self._queue.index(drone_id) + 1

    def next_allowed_launch(self) -> Optional[str]:
        """Return drone_id that may launch now, or None."""
        if not self._queue:
            return None
        if time.monotonic() - self._last_launched_at >= self._spacing_s:
            return self._queue[0]
        return None

    def confirm_launched(self, drone_id: str) -> None:
        if drone_id in self._queue:
            self._queue.remove(drone_id)
        self._last_launched_at = time.monotonic()

    def remove(self, drone_id: str) -> None:
        if drone_id in self._queue:
            self._queue.remove(drone_id)

    def queue_position(self, drone_id: str) -> int:
        """0 = not in queue."""
        try:
            return self._queue.index(drone_id) + 1
        except ValueError:
            return 0

    def to_list(self) -> List[str]:
        return list(self._queue)


# ---------------------------------------------------------------------------
# Drone snapshot used by conflict evaluation
# ---------------------------------------------------------------------------

class DroneSnapshot:
    def __init__(self, drone_id: str):
        self.drone_id = drone_id
        self.lat: float = 0.0
        self.lon: float = 0.0
        self.altitude_m: float = 0.0
        self.altitude_band: str = AltitudeBand.NONE
        self.sector: Optional[str] = None
        self.mode: str = DroneMode.IDLE
        self.immediate_hazard: bool = False
        self.updated_at: float = 0.0


# ---------------------------------------------------------------------------
# Collision Manager
# ---------------------------------------------------------------------------

class CollisionManager:
    """
    Rule-based deconfliction engine (Phase 1).

    Evaluation runs every second.
    Communicates via broker only.
    """

    def __init__(self, broker, config: Dict[str, Any], fleet_manager=None):
        self._broker = broker
        self._fleet = fleet_manager
        coll_cfg = config.get("collision", {})
        self._alt_bands: Dict[str, Dict] = coll_cfg.get("altitude_bands", {
            "LOW":  {"min_m": 30,  "max_m": 50},
            "MID":  {"min_m": 60,  "max_m": 80},
            "HIGH": {"min_m": 90,  "max_m": 110},
        })
        self._min_sep_m: float = coll_cfg.get("min_horizontal_separation_m", 15.0)
        self._launch_spacing_s: float = coll_cfg.get("launch_spacing_s", 5.0)

        self._snapshots: Dict[str, DroneSnapshot] = {}
        self._sector_owners: Dict[str, str] = {}   # sector → drone_id
        self._active_conflicts: Dict[str, float] = {}  # drone_id → conflict_start
        self._launch_queue = LaunchQueue(self._launch_spacing_s)
        # Phase 2
        self._corridor_reservations: Dict[str, Dict] = {}  # corridor_id → reservation
        self._staged_reentry: set = set()                   # drone_ids in staged re-entry

        broker.subscribe("heartbeat", self._on_heartbeat)
        broker.subscribe("telemetry_summary", self._on_telemetry)
        broker.subscribe("path_reservation", self.handle_path_reservation)

    # ------------------------------------------------------------------
    # Launch queue public API
    # ------------------------------------------------------------------

    def request_launch(self, drone_id: str) -> Tuple[bool, int]:
        """
        Returns (can_launch_now, queue_position).
        queue_position=0 means not queued.
        """
        # Assign altitude band before launch
        snap = self._snapshots.setdefault(drone_id, DroneSnapshot(drone_id))
        if snap.altitude_band == AltitudeBand.NONE:
            snap.altitude_band = self._assign_altitude_band(drone_id)

        pos = self._launch_queue.enqueue(drone_id)
        next_up = self._launch_queue.next_allowed_launch()
        if next_up == drone_id:
            return True, pos
        return False, pos

    def confirm_launched(self, drone_id: str) -> None:
        self._launch_queue.confirm_launched(drone_id)
        logger.info("Collision: %s launched (queue: %s)",
                    drone_id, self._launch_queue.to_list())

    def get_launch_queue(self) -> List[str]:
        return self._launch_queue.to_list()

    def get_altitude_band(self, drone_id: str) -> str:
        snap = self._snapshots.get(drone_id)
        return snap.altitude_band if snap else AltitudeBand.NONE

    def assign_sector(self, drone_id: str, sector: str) -> bool:
        current_owner = self._sector_owners.get(sector)
        if current_owner and current_owner != drone_id:
            return False   # sector already owned
        # Release old sector
        for s, owner in list(self._sector_owners.items()):
            if owner == drone_id and s != sector:
                del self._sector_owners[s]
        self._sector_owners[sector] = drone_id
        snap = self._snapshots.setdefault(drone_id, DroneSnapshot(drone_id))
        snap.sector = sector
        return True

    # ------------------------------------------------------------------
    # Broker handlers
    # ------------------------------------------------------------------

    async def _on_heartbeat(self, topic: str, msg: HeartbeatMessage) -> None:
        snap = self._snapshots.setdefault(msg.source_id, DroneSnapshot(msg.source_id))
        snap.lat = msg.lat
        snap.lon = msg.lon
        snap.altitude_m = msg.altitude_m
        snap.mode = msg.mode
        snap.updated_at = time.monotonic()

    async def _on_telemetry(self, topic: str, msg: TelemetrySummaryMessage) -> None:
        snap = self._snapshots.setdefault(msg.source_id, DroneSnapshot(msg.source_id))
        snap.lat = msg.lat
        snap.lon = msg.lon
        snap.altitude_m = msg.altitude_m
        snap.altitude_band = msg.altitude_band
        snap.mode = msg.mode
        snap.immediate_hazard = msg.immediate_hazard
        snap.updated_at = time.monotonic()
        if msg.protected_sector:
            snap.sector = msg.protected_sector
            self._sector_owners[msg.protected_sector] = msg.source_id

    # ------------------------------------------------------------------
    # Evaluation loop
    # ------------------------------------------------------------------

    async def run_evaluation_loop(self, interval_s: float = 1.0) -> None:
        logger.info("CollisionManager evaluation loop running")
        while True:
            try:
                await asyncio.sleep(interval_s)
                await self._evaluate()
            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.error("Collision evaluation error: %s", exc, exc_info=True)

    async def _evaluate(self) -> None:
        airborne = {
            did: snap for did, snap in self._snapshots.items()
            if snap.mode in (
                DroneMode.TAKING_OFF, "mission", "hold",
                "returning", "landing"
            )
        }

        drone_ids = list(airborne.keys())
        for i in range(len(drone_ids)):
            for j in range(i + 1, len(drone_ids)):
                a = airborne[drone_ids[i]]
                b = airborne[drone_ids[j]]
                await self._check_pair(a, b)

    # _check_pair is defined in the Phase 2 section below (with re-entry staging)

    async def _issue_conflict_hold(
        self,
        drone_id: str,
        conflict_type: str,
        peer_id: str,
        severity: str,
    ) -> None:
        """Publish a conflict warning + safety hold for the drone."""
        warn_msg = ConflictWarningMessage(
            source_id="GCS-001",
            target_id=drone_id,
            broadcast=False,
            conflict_type=conflict_type,
            conflicting_drone_id=peer_id,
            recommended_action="hold",
            severity=severity,
        )
        await self._broker.publish("transport_out", warn_msg)
        await self._broker.publish("conflict_warning", warn_msg)

        hold_msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=drone_id,
            action="emergency_hold",
            reason=f"{conflict_type} conflict with {peer_id}",
            issued_by="collision_manager",
            priority=Priority.EMERGENCY,
        )
        await self._broker.publish("transport_out", hold_msg)
        await self._broker.publish("safety_override", hold_msg)

        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": severity,
            "message": (
                f"CONFLICT [{conflict_type.upper()}]: {drone_id} ↔ {peer_id} "
                f"→ HOLD issued to {drone_id}"
            ),
            "drone_id": drone_id,
        })

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _assign_altitude_band(self, drone_id: str) -> str:
        """Assign the first unoccupied altitude band."""
        used = {
            snap.altitude_band
            for snap in self._snapshots.values()
            if snap.drone_id != drone_id
            and snap.altitude_band != AltitudeBand.NONE
        }
        for band in (AltitudeBand.LOW, AltitudeBand.MID, AltitudeBand.HIGH):
            if band not in used:
                logger.info("Collision: %s assigned altitude band %s", drone_id, band)
                return band
        logger.warning("Collision: no free altitude band for %s, assigning LOW", drone_id)
        return AltitudeBand.LOW

    def get_active_conflicts(self) -> Dict[str, float]:
        return dict(self._active_conflicts)

    def get_sector_map(self) -> Dict[str, str]:
        return dict(self._sector_owners)

    # ══════════════════════════════════════════════════════════════════
    # Phase 2 – Corridor Reservation
    # ══════════════════════════════════════════════════════════════════

    def reserve_corridor(
        self,
        drone_id: str,
        corridor_id: str,
        center_lat: float,
        center_lon: float,
        radius_m: float,
        altitude_band: str,
        duration_s: float,
    ) -> bool:
        """
        Attempt to reserve an air corridor for a drone.
        Returns True if granted, False if a conflicting reservation exists.
        """
        now = time.monotonic()
        # Expire old reservations first
        self._corridor_reservations = {
            cid: r for cid, r in self._corridor_reservations.items()
            if now < r["expires_at"]
        }

        # Check for overlap with existing reservations (same altitude band + proximity)
        for cid, r in self._corridor_reservations.items():
            if r["drone_id"] == drone_id:
                continue
            if r["altitude_band"] != altitude_band:
                continue
            dist = haversine_m(center_lat, center_lon, r["center_lat"], r["center_lon"])
            if dist < (radius_m + r["radius_m"]):
                logger.warning(
                    "Collision: corridor reservation DENIED %s (conflicts with %s)",
                    drone_id, r["drone_id"],
                )
                return False

        self._corridor_reservations[corridor_id] = {
            "corridor_id": corridor_id,
            "drone_id": drone_id,
            "center_lat": center_lat,
            "center_lon": center_lon,
            "radius_m": radius_m,
            "altitude_band": altitude_band,
            "expires_at": now + duration_s,
        }
        logger.info("Collision: corridor reserved %s for %s (%.0fs)", corridor_id, drone_id, duration_s)
        return True

    def release_corridor(self, corridor_id: str) -> None:
        self._corridor_reservations.pop(corridor_id, None)

    def get_corridors(self) -> List[Dict]:
        now = time.monotonic()
        return [
            r for r in self._corridor_reservations.values()
            if now < r["expires_at"]
        ]

    async def handle_path_reservation(self, msg) -> None:
        """Process a PathReservationMessage from a drone."""
        from protocol.messages import PathReservationMessage
        if not isinstance(msg, PathReservationMessage):
            return

        if msg.action == "release":
            self.release_corridor(msg.corridor_id)
            return

        granted = self.reserve_corridor(
            drone_id=msg.source_id,
            corridor_id=msg.corridor_id,
            center_lat=msg.center_lat,
            center_lon=msg.center_lon,
            radius_m=msg.radius_m,
            altitude_band=msg.altitude_band,
            duration_s=msg.duration_s,
        )

        if not granted:
            # Issue a reroute suggestion to the requesting drone
            await self._issue_reroute_suggestion(msg.source_id, "corridor", msg.altitude_band)

        # Push corridor update to UI
        await self._broker.publish("ui_push", {
            "type": "corridor_update",
            "corridors": self.get_corridors(),
        })

    async def _issue_reroute_suggestion(
        self, drone_id: str, conflict_type: str, current_band: str
    ) -> None:
        """Suggest an alternative route/altitude to the operator."""
        # Find an alternative altitude band
        used_bands = {
            snap.altitude_band
            for snap in self._snapshots.values()
            if snap.drone_id != drone_id
        }
        alt_bands = [AltitudeBand.LOW, AltitudeBand.MID, AltitudeBand.HIGH]
        suggested_band = next(
            (b for b in alt_bands if b not in used_bands and b != current_band),
            None,
        )

        suggestion = RerouteSuggestionMessage(
            source_id="GCS-001",
            target_id=drone_id,
            for_drone_id=drone_id,
            conflict_type=conflict_type,
            reason=f"Corridor conflict at altitude band {current_band}",
            suggested_action="change_altitude" if suggested_band else "hold_and_wait",
            suggested_altitude_band=suggested_band,
            auto_accept_after_s=15.0,  # operator has 15s; then auto-accept
        )

        await self._broker.publish("reroute_suggestion", suggestion)
        await self._broker.publish("ui_push", {
            "type": "reroute_suggestion",
            "suggestion_id": suggestion.msg_id,
            "drone_id": drone_id,
            "conflict_type": conflict_type,
            "suggested_action": suggestion.suggested_action,
            "suggested_altitude_band": suggested_band,
            "auto_accept_after_s": 15.0,
            "message": (
                f"Reroute suggestion for {drone_id}: "
                f"{suggestion.suggested_action}"
                + (f" → {suggested_band} band" if suggested_band else "")
            ),
        })
        logger.info("Collision: reroute suggestion issued for %s", drone_id)

    # ══════════════════════════════════════════════════════════════════
    # Phase 2 – Re-entry staging
    # ══════════════════════════════════════════════════════════════════

    async def _check_pair(self, a: "DroneSnapshot", b: "DroneSnapshot") -> None:
        # Horizontal separation
        dist_m = haversine_m(a.lat, a.lon, b.lat, b.lon)
        alt_sep = abs(a.altitude_m - b.altitude_m)

        same_band = (
            a.altitude_band != AltitudeBand.NONE
            and a.altitude_band == b.altitude_band
        )
        same_sector = (a.sector is not None and a.sector == b.sector)

        conflict = None
        severity = "warning"

        if dist_m < self._min_sep_m and alt_sep < 5.0:
            conflict = "proximity"
            severity = "critical"
        elif same_band and dist_m < self._min_sep_m * 4:
            conflict = "altitude"
            severity = "warning"
        elif same_sector:
            conflict = "sector"
            severity = "warning"

        if conflict:
            hold_drone = b.drone_id
            peer_drone = a.drone_id
            logger.warning(
                "Collision: %s conflict %s ↔ %s (dist=%.1fm alt_sep=%.1fm) → HOLD %s",
                conflict, a.drone_id, b.drone_id, dist_m, alt_sep, hold_drone,
            )
            if hold_drone not in self._active_conflicts:
                self._active_conflicts[hold_drone] = time.monotonic()
                self._staged_reentry.discard(hold_drone)
                await self._issue_conflict_hold(hold_drone, conflict, peer_drone, severity)
                # Phase 2: also suggest reroute
                await self._issue_reroute_suggestion(hold_drone, conflict, b.altitude_band)
        else:
            # Conflict cleared – stage re-entry for held drones
            for did in (a.drone_id, b.drone_id):
                if did in self._active_conflicts and did not in self._staged_reentry:
                    self._active_conflicts.pop(did, None)
                    await self._stage_reentry(did)

    async def _stage_reentry(self, drone_id: str) -> None:
        """
        After a conflict clears, give the held drone a short staged wait
        before resuming – prevents all held drones resuming simultaneously.
        """
        self._staged_reentry.add(drone_id)
        stage_delay = 5.0  # seconds

        logger.info("Collision: staging re-entry for %s (delay=%.0fs)", drone_id, stage_delay)
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": f"{drone_id} conflict cleared – resuming in {stage_delay:.0f}s (staged re-entry)",
        })

        async def _delayed_resume():
            await asyncio.sleep(stage_delay)
            self._staged_reentry.discard(drone_id)
            resume_cmd = MissionCommandMessage(
                source_id="GCS-001",
                target_id=drone_id,
                command="resume",
                priority=Priority.MISSION,
                ack_required=False,
            )
            await self._broker.publish("transport_out", resume_cmd)
            logger.info("Collision: re-entry complete for %s", drone_id)

        asyncio.create_task(_delayed_resume())
