"""
FxUAV Patrol Manager (Phase 2)

Manages named patrol zones and coordinates multi-drone coverage.

Responsibilities:
  - Define patrol zones as named geographic rectangles
  - Assign drones to zones (one drone per zone)
  - Track coverage status (covered / uncovered)
  - When a drone goes LOST, publish a reassignment suggestion to the operator
  - When operator confirms, send SectorReassignmentMessage to replacement drone
  - Automatic redistribution: operator-supervised in Phase 2 (not autonomous)
  - Push zone state to UI so zones render as colored polygons on the map

Zone states:
  COVERED   – a live drone is assigned to this zone
  UNCOVERED – the assigned drone is lost/stale
  UNASSIGNED – no drone assigned

Phase 3 will add fully autonomous redistribution without operator confirmation.
"""

import asyncio
import logging
import time
import uuid
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    SectorReassignmentMessage,
    MissionCommandMessage,
    Priority,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Zone definition
# ---------------------------------------------------------------------------

@dataclass
class PatrolZone:
    zone_id: str
    name: str
    sw_lat: float           # south-west corner
    sw_lon: float
    ne_lat: float           # north-east corner
    ne_lon: float
    color: str = "#0d6efd"

    assigned_drone: Optional[str] = None
    status: str = "unassigned"  # unassigned | covered | uncovered

    def center(self) -> Tuple[float, float]:
        return (
            (self.sw_lat + self.ne_lat) / 2,
            (self.sw_lon + self.ne_lon) / 2,
        )

    def patrol_waypoints(self) -> List[Dict]:
        """Generate a square patrol route within this zone."""
        lat_pad = (self.ne_lat - self.sw_lat) * 0.1
        lon_pad = (self.ne_lon - self.sw_lon) * 0.1
        return [
            {"lat": self.sw_lat + lat_pad, "lon": self.sw_lon + lon_pad},
            {"lat": self.ne_lat - lat_pad, "lon": self.sw_lon + lon_pad},
            {"lat": self.ne_lat - lat_pad, "lon": self.ne_lon - lon_pad},
            {"lat": self.sw_lat + lat_pad, "lon": self.ne_lon - lon_pad},
        ]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "zone_id": self.zone_id,
            "name": self.name,
            "sw_lat": self.sw_lat,
            "sw_lon": self.sw_lon,
            "ne_lat": self.ne_lat,
            "ne_lon": self.ne_lon,
            "color": self.color,
            "assigned_drone": self.assigned_drone,
            "status": self.status,
            "center": list(self.center()),
        }


# ---------------------------------------------------------------------------
# Fallback zones used only if config has no patrol.zones section
# ---------------------------------------------------------------------------

_FALLBACK_ZONES = [
    PatrolZone(
        zone_id="ZONE_A", name="Zone Alpha",
        sw_lat=28.6100, sw_lon=77.2050,
        ne_lat=28.6150, ne_lon=77.2100,
        color="#0d6efd",
    ),
    PatrolZone(
        zone_id="ZONE_B", name="Zone Bravo",
        sw_lat=28.6150, sw_lon=77.2050,
        ne_lat=28.6200, ne_lon=77.2100,
        color="#198754",
    ),
    PatrolZone(
        zone_id="ZONE_C", name="Zone Charlie",
        sw_lat=28.6150, sw_lon=77.2100,
        ne_lat=28.6200, ne_lon=77.2150,
        color="#dc3545",
    ),
]


def _zones_from_config(config: Dict[str, Any]) -> List[PatrolZone]:
    zones_cfg = config.get("patrol", {}).get("zones", [])
    if not zones_cfg:
        return list(_FALLBACK_ZONES)
    return [
        PatrolZone(
            zone_id=z["id"],
            name=z.get("name", z["id"]),
            sw_lat=z["sw_lat"], sw_lon=z["sw_lon"],
            ne_lat=z["ne_lat"], ne_lon=z["ne_lon"],
            color=z.get("color", "#0d6efd"),
        )
        for z in zones_cfg
    ]


# ---------------------------------------------------------------------------
# Patrol Manager
# ---------------------------------------------------------------------------

class PatrolManager:
    """
    Operator-supervised coordinated patrol for Phase 2.
    All redistribution decisions are suggested to the operator; operator confirms.
    """

    def __init__(self, broker, config: Dict[str, Any], fleet_manager=None):
        self._broker = broker
        self._fleet = fleet_manager
        self._zones: Dict[str, PatrolZone] = {
            z.zone_id: z for z in _zones_from_config(config)
        }
        self._drone_zone: Dict[str, str] = {}      # drone_id → zone_id
        self._pending_suggestions: Dict[str, Dict] = {}  # suggestion_id → suggestion

        broker.subscribe("drone_lost", self._on_drone_lost)
        broker.subscribe("mission_ack", self._on_ack)

    # ------------------------------------------------------------------
    # Zone management
    # ------------------------------------------------------------------

    def assign_drone_to_zone(self, drone_id: str, zone_id: str) -> bool:
        zone = self._zones.get(zone_id)
        if zone is None:
            return False
        # Release any existing zone for this drone
        old_zone_id = self._drone_zone.get(drone_id)
        if old_zone_id and old_zone_id != zone_id:
            old_zone = self._zones.get(old_zone_id)
            if old_zone and old_zone.assigned_drone == drone_id:
                old_zone.assigned_drone = None
                old_zone.status = "unassigned"

        zone.assigned_drone = drone_id
        zone.status = "covered"
        self._drone_zone[drone_id] = zone_id
        logger.info("Patrol: %s assigned to %s (%s)", drone_id, zone_id, zone.name)
        return True

    def get_zone_for_drone(self, drone_id: str) -> Optional[PatrolZone]:
        zid = self._drone_zone.get(drone_id)
        return self._zones.get(zid) if zid else None

    def get_all_zones(self) -> Dict[str, Dict]:
        return {zid: z.to_dict() for zid, z in self._zones.items()}

    def get_uncovered_zones(self) -> List[PatrolZone]:
        return [z for z in self._zones.values() if z.status != "covered"]

    def get_coverage_status(self) -> Dict[str, Any]:
        total = len(self._zones)
        covered = sum(1 for z in self._zones.values() if z.status == "covered")
        return {
            "total_zones": total,
            "covered": covered,
            "uncovered": total - covered,
            "coverage_pct": round(100 * covered / total, 1) if total else 0,
        }

    # ------------------------------------------------------------------
    # Redistribution (operator-confirmed)
    # ------------------------------------------------------------------

    async def suggest_reassignment(
        self,
        lost_drone_id: str,
        to_drone_id: str,
        zone_id: str,
        reason: str = "drone_lost",
    ) -> str:
        """Create a reassignment suggestion for the operator to confirm."""
        suggestion_id = str(uuid.uuid4())[:8].upper()
        suggestion = {
            "suggestion_id": suggestion_id,
            "zone_id": zone_id,
            "from_drone_id": lost_drone_id,
            "to_drone_id": to_drone_id,
            "reason": reason,
            "created_at": time.monotonic(),
        }
        self._pending_suggestions[suggestion_id] = suggestion

        zone = self._zones.get(zone_id, PatrolZone(zone_id, zone_id, 0,0,0,0))
        await self._broker.publish("ui_push", {
            "type": "reassignment_suggestion",
            "suggestion_id": suggestion_id,
            "zone_id": zone_id,
            "zone_name": zone.name,
            "from_drone": lost_drone_id,
            "to_drone": to_drone_id,
            "reason": reason,
            "message": (
                f"{lost_drone_id} lost coverage of {zone.name}. "
                f"Suggest reassigning to {to_drone_id}."
            ),
        })
        logger.info("Patrol: reassignment suggestion %s: %s → %s zone=%s",
                    suggestion_id, lost_drone_id, to_drone_id, zone_id)
        return suggestion_id

    async def confirm_reassignment(self, suggestion_id: str) -> bool:
        """Operator confirms a reassignment suggestion."""
        suggestion = self._pending_suggestions.pop(suggestion_id, None)
        if suggestion is None:
            return False

        zone_id = suggestion["zone_id"]
        to_drone = suggestion["to_drone_id"]
        from_drone = suggestion["from_drone_id"]

        # Update zone assignment
        self.assign_drone_to_zone(to_drone, zone_id)

        # Send sector reassignment command to the replacement drone
        msg = SectorReassignmentMessage(
            source_id="GCS-001",
            target_id=to_drone,
            zone_id=zone_id,
            from_drone_id=from_drone,
            to_drone_id=to_drone,
            reason=suggestion["reason"],
        )
        await self._broker.publish("transport_out", msg)

        # Also send updated patrol waypoints as a new mission
        zone = self._zones.get(zone_id)
        if zone:
            waypoints = zone.patrol_waypoints()
            await self._broker.publish("patrol_new_mission", {
                "drone_id": to_drone,
                "zone_id": zone_id,
                "waypoints": waypoints,
            })

        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": f"Reassignment confirmed: {to_drone} now covers {zone_id}",
        })
        await self._push_zone_update()
        logger.info("Patrol: reassignment confirmed %s", suggestion_id)
        return True

    async def dismiss_suggestion(self, suggestion_id: str) -> None:
        self._pending_suggestions.pop(suggestion_id, None)

    # ------------------------------------------------------------------
    # Broker handlers
    # ------------------------------------------------------------------

    async def _on_drone_lost(self, topic: str, drone_id: str) -> None:
        """When a drone is lost, mark its zone uncovered and suggest reassignment."""
        zone_id = self._drone_zone.get(drone_id)
        if zone_id is None:
            return

        zone = self._zones.get(zone_id)
        if zone:
            zone.status = "uncovered"
            logger.warning("Patrol: %s LOST – zone %s now uncovered", drone_id, zone_id)

        await self._push_zone_update()

        # Find best available replacement drone (live, not already assigned to a zone,
        # or assigned to a less critical zone)
        replacement = self._find_replacement(drone_id)
        if replacement:
            await self.suggest_reassignment(drone_id, replacement, zone_id)
        else:
            await self._broker.publish("ui_push", {
                "type": "alert",
                "severity": "warning",
                "message": f"Zone {zone_id} uncovered – no available replacement drone",
            })

    async def _on_ack(self, topic: str, msg: Any) -> None:
        pass  # future: track reassignment acceptance

    # ------------------------------------------------------------------
    # Push zone state to UI
    # ------------------------------------------------------------------

    async def _push_zone_update(self) -> None:
        await self._broker.publish("ui_push", {
            "type": "zone_update",
            "zones": self.get_all_zones(),
            "coverage": self.get_coverage_status(),
        })

    async def push_initial_zones(self) -> None:
        await self._push_zone_update()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _find_replacement(self, lost_drone_id: str) -> Optional[str]:
        """Find a live drone not already covering a critical zone."""
        if self._fleet is None:
            return None
        for drone in self._fleet.get_all_drones():
            if drone.drone_id == lost_drone_id:
                continue
            if drone.is_lost or drone.is_stale:
                continue
            # Prefer drones not assigned to any zone
            if drone.drone_id not in self._drone_zone:
                return drone.drone_id
        # Fallback: any live drone
        for drone in self._fleet.get_all_drones():
            if drone.drone_id != lost_drone_id and not drone.is_lost:
                return drone.drone_id
        return None

    def get_pending_suggestions(self) -> Dict[str, Dict]:
        return dict(self._pending_suggestions)
