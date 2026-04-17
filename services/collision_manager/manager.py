"""
FxUAV Collision Manager (Phase 1)

Implements Layer B networked deconfliction:
  - Altitude band separation (LOW / MID / HIGH)
  - Launch queue with configurable spacing
  - Sector ownership (one drone per sector)
  - Proximity conflict detection
  - Hold-on-conflict: issues HOLD to the lower-priority drone

Does NOT stream raw sensor data – operates on compact telemetry summaries.
Onboard Layer A protection is handled by the vehicle agent itself.
Layer C supervisor actions are handled by the safety engine.

Broadcast of compact conflict warnings is cheap on the P900 mesh.
"""

import asyncio
import logging
import math
import time
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    ConflictWarningMessage,
    SafetyOverrideMessage,
    TelemetrySummaryMessage,
    HeartbeatMessage,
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

        broker.subscribe("heartbeat", self._on_heartbeat)
        broker.subscribe("telemetry_summary", self._on_telemetry)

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

    async def _check_pair(self, a: DroneSnapshot, b: DroneSnapshot) -> None:
        # Horizontal separation
        dist_m = haversine_m(a.lat, a.lon, b.lat, b.lon)

        # Vertical separation
        alt_sep = abs(a.altitude_m - b.altitude_m)

        # Same altitude band
        same_band = (
            a.altitude_band != AltitudeBand.NONE
            and a.altitude_band == b.altitude_band
        )

        # Same sector conflict
        same_sector = (
            a.sector is not None
            and a.sector == b.sector
        )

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
            # Choose lower-priority drone to hold (higher drone_id = lower priority here)
            hold_drone = b.drone_id   # simple heuristic; Phase 2 adds proper priority
            peer_drone = a.drone_id

            logger.warning(
                "Collision: %s conflict %s ↔ %s (dist=%.1fm alt_sep=%.1fm) → HOLD %s",
                conflict, a.drone_id, b.drone_id, dist_m, alt_sep, hold_drone,
            )

            if hold_drone not in self._active_conflicts:
                self._active_conflicts[hold_drone] = time.monotonic()
                await self._issue_conflict_hold(hold_drone, conflict, peer_drone, severity)
        else:
            # Clear resolved conflicts
            self._active_conflicts.pop(a.drone_id, None)
            self._active_conflicts.pop(b.drone_id, None)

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
