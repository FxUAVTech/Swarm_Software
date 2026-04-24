"""
FxUAV Formation Manager (Phase 2)

Manages coordinated multi-drone formations:
  SPREAD       – drones patrol independent sectors for maximum coverage
  LEADER_FOLLOW – followers maintain position offsets relative to the leader's sector
  RELAY_CHAIN   – one drone positioned as a radio relay between GCS and formation

Key design points:
  - Leader-follower is NOT real-time position slaving.
    Leader broadcasts compact intent (next sector, heading).
    FormationManager computes follower waypoints on the ground and sends
    them as normal mission commands. No continuous peer-to-peer streams.
  - Relay positioning is computed as midpoint between GCS and the formation leader.
    Relay receives a goto_waypoint command at low frequency (when formation moves).
  - On leader loss: formation transitions to DEGRADED state.
    Operator gets a suggestion (auto-accepted in sim after timeout).
    Phase 3 adds distributed leader election.
  - All formation changes go through the broker as FormationCommandMessage.

Formation integrity states:
  INTACT    – all assigned drones alive and in position
  DEGRADED  – one or more drones lost but formation partially functional
  BROKEN    – leader lost and no reassignment yet
"""

import asyncio
import logging
import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    FormationCommandMessage,
    FormationOffsetEntry,
    IntentBroadcastMessage,
    MissionCommandMessage,
    Priority,
    DroneRole,
    AltitudeBand,
)

logger = logging.getLogger(__name__)

EARTH_RADIUS_M = 6_371_000.0


def _offset_position(
    lat: float, lon: float, north_m: float, east_m: float
) -> Tuple[float, float]:
    """Offset a GPS point by north_m north and east_m east."""
    new_lat = lat + (north_m / EARTH_RADIUS_M) * (180 / math.pi)
    new_lon = lon + (east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat)))) * (180 / math.pi)
    return new_lat, new_lon


def _midpoint(
    lat1: float, lon1: float, lat2: float, lon2: float
) -> Tuple[float, float]:
    return (lat1 + lat2) / 2, (lon1 + lon2) / 2


# ---------------------------------------------------------------------------
# Formation types
# ---------------------------------------------------------------------------

class FormationType:
    SPREAD       = "spread"
    LEADER_FOLLOW = "leader_follow"
    RELAY_CHAIN   = "relay_chain"


# ---------------------------------------------------------------------------
# Formation integrity
# ---------------------------------------------------------------------------

class FormationIntegrity:
    INTACT   = "intact"
    DEGRADED = "degraded"
    BROKEN   = "broken"


# ---------------------------------------------------------------------------
# Formation state
# ---------------------------------------------------------------------------

@dataclass
class FormationState:
    formation_type: str = FormationType.SPREAD
    leader_id: Optional[str] = None
    relay_id: Optional[str] = None
    follower_ids: List[str] = field(default_factory=list)
    offsets: Dict[str, Tuple[float, float, float]] = field(default_factory=dict)
    # (north_m, east_m, alt_m) per follower
    integrity: str = FormationIntegrity.INTACT
    last_leader_lat: float = 0.0
    last_leader_lon: float = 0.0
    last_relay_update_time: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "formation_type": self.formation_type,
            "leader_id": self.leader_id,
            "relay_id": self.relay_id,
            "follower_ids": self.follower_ids,
            "integrity": self.integrity,
            "offsets": {
                did: {"north_m": o[0], "east_m": o[1], "alt_m": o[2]}
                for did, o in self.offsets.items()
            },
        }


# ---------------------------------------------------------------------------
# Formation Manager
# ---------------------------------------------------------------------------

class FormationManager:
    """
    Manages formation type, leader election (operator-supervised in Phase 2),
    relay positioning, and follower waypoint computation.
    """

    # How far the leader must move before relay repositions
    RELAY_REPOSITION_THRESHOLD_M = 50.0
    # How often to check formation integrity
    INTEGRITY_CHECK_INTERVAL_S = 3.0

    def __init__(self, broker, config: Dict[str, Any], fleet_manager=None):
        self._broker = broker
        self._fleet = fleet_manager
        self._formation = FormationState()
        self._pending_leader_suggestion: Optional[str] = None

        gcs_pos = config.get("gcs", {}).get("position", {})
        self._gcs_lat: float = gcs_pos.get("lat", 28.6139)
        self._gcs_lon: float = gcs_pos.get("lon", 77.2090)

        broker.subscribe("intent_broadcast", self._on_intent_broadcast)
        broker.subscribe("drone_lost", self._on_drone_lost)

    # ------------------------------------------------------------------
    # Formation setup (called by operator or simulator)
    # ------------------------------------------------------------------

    async def set_formation(
        self,
        formation_type: str,
        leader_id: str,
        follower_ids: List[str],
        relay_id: Optional[str] = None,
        offsets: Optional[Dict[str, Tuple[float, float, float]]] = None,
    ) -> None:
        self._formation.formation_type = formation_type
        self._formation.leader_id = leader_id
        self._formation.follower_ids = follower_ids
        self._formation.relay_id = relay_id
        self._formation.integrity = FormationIntegrity.INTACT

        if offsets:
            self._formation.offsets = offsets
        else:
            # Default offsets: followers spread 50m apart laterally
            self._formation.offsets = {}
            for i, fid in enumerate(follower_ids):
                self._formation.offsets[fid] = (0.0, (i + 1) * 50.0, 0.0)

        # Update roles in fleet manager
        if self._fleet:
            self._fleet.assign_role(leader_id, DroneRole.LEADER)
            for fid in follower_ids:
                self._fleet.assign_role(fid, DroneRole.FOLLOWER)
            if relay_id:
                self._fleet.assign_role(relay_id, DroneRole.RELAY)

        # Broadcast formation command to all drones
        offset_entries = [
            FormationOffsetEntry(
                drone_id=did,
                lat_offset_m=self._formation.offsets.get(did, (0, 0, 0))[0],
                lon_offset_m=self._formation.offsets.get(did, (0, 0, 0))[1],
                alt_offset_m=self._formation.offsets.get(did, (0, 0, 0))[2],
            )
            for did in follower_ids
        ]
        cmd = FormationCommandMessage(
            source_id="GCS-001",
            broadcast=True,
            formation_type=formation_type,
            leader_id=leader_id,
            relay_id=relay_id,
            offsets=offset_entries,
        )
        await self._broker.publish("transport_out", cmd)
        await self._broker.publish("formation_changed", self._formation.to_dict())
        await self._push_formation_update()

        logger.info(
            "Formation: type=%s leader=%s followers=%s relay=%s",
            formation_type, leader_id, follower_ids, relay_id,
        )

    async def change_leader(self, new_leader_id: str) -> None:
        """Operator-confirmed leader change."""
        old_leader = self._formation.leader_id
        followers = [
            fid for fid in
            ([old_leader] + self._formation.follower_ids)
            if fid != new_leader_id and fid is not None
        ]
        await self.set_formation(
            formation_type=self._formation.formation_type,
            leader_id=new_leader_id,
            follower_ids=followers,
            relay_id=self._formation.relay_id,
            offsets=self._formation.offsets,
        )
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": f"Formation: {new_leader_id} is now LEADER (was {old_leader})",
        })
        logger.info("Formation: leader changed %s → %s", old_leader, new_leader_id)

    # ------------------------------------------------------------------
    # Intent broadcast handler – compute follower waypoints
    # ------------------------------------------------------------------

    async def _on_intent_broadcast(
        self, topic: str, msg: IntentBroadcastMessage
    ) -> None:
        """Leader broadcasts intent → compute and dispatch follower waypoints."""
        if msg.source_id != self._formation.leader_id:
            return
        if self._formation.formation_type != FormationType.LEADER_FOLLOW:
            return

        # Get leader's current position from fleet manager
        leader_drone = self._fleet.get_drone(msg.source_id) if self._fleet else None
        if leader_drone is None:
            return

        leader_lat = leader_drone.lat
        leader_lon = leader_drone.lon

        # Update relay position if leader moved significantly
        await self._maybe_reposition_relay(leader_lat, leader_lon)

        self._formation.last_leader_lat = leader_lat
        self._formation.last_leader_lon = leader_lon

        # Compute and dispatch waypoints for each follower
        for follower_id in self._formation.follower_ids:
            offset = self._formation.offsets.get(follower_id, (0.0, 50.0, 0.0))
            north_m, east_m, alt_m = offset

            target_lat, target_lon = _offset_position(
                leader_lat, leader_lon, north_m, east_m
            )

            waypoint_cmd = MissionCommandMessage(
                source_id="GCS-001",
                target_id=follower_id,
                command="goto_waypoint",
                params={
                    "lat": round(target_lat, 7),
                    "lon": round(target_lon, 7),
                    "alt_m": leader_drone.altitude_m + alt_m,
                    "reason": "formation_follow",
                },
                priority=Priority.MISSION,
                ack_required=False,   # high frequency; no ack to save bandwidth
            )
            await self._broker.publish("transport_out", waypoint_cmd)

    async def _maybe_reposition_relay(self, leader_lat: float, leader_lon: float) -> None:
        """Reposition the relay drone if leader has moved far enough."""
        relay_id = self._formation.relay_id
        if relay_id is None:
            return

        # Check if leader moved enough to warrant relay reposition
        last_lat = self._formation.last_leader_lat
        last_lon = self._formation.last_leader_lon
        if last_lat == 0.0 and last_lon == 0.0:
            moved_m = self.RELAY_REPOSITION_THRESHOLD_M + 1  # force first reposition
        else:
            d_lat = math.radians(leader_lat - last_lat) * EARTH_RADIUS_M
            d_lon = math.radians(leader_lon - last_lon) * EARTH_RADIUS_M * math.cos(math.radians(leader_lat))
            moved_m = math.sqrt(d_lat ** 2 + d_lon ** 2)

        if moved_m < self.RELAY_REPOSITION_THRESHOLD_M:
            return

        # Compute relay position = midpoint between GCS and leader
        relay_lat, relay_lon = _midpoint(self._gcs_lat, self._gcs_lon, leader_lat, leader_lon)

        relay_cmd = MissionCommandMessage(
            source_id="GCS-001",
            target_id=relay_id,
            command="goto_waypoint",
            params={
                "lat": round(relay_lat, 7),
                "lon": round(relay_lon, 7),
                "alt_m": 70.0,   # relay flies at MID band
                "reason": "relay_reposition",
            },
            priority=Priority.MISSION,
            ack_required=False,
        )
        await self._broker.publish("transport_out", relay_cmd)
        self._formation.last_relay_update_time = time.monotonic()

        logger.info(
            "Formation: relay %s repositioned to (%.5f, %.5f)",
            relay_id, relay_lat, relay_lon,
        )

    # ------------------------------------------------------------------
    # Drone lost handler – formation integrity
    # ------------------------------------------------------------------

    async def _on_drone_lost(self, topic: str, drone_id: str) -> None:
        f = self._formation
        if drone_id == f.leader_id:
            f.integrity = FormationIntegrity.BROKEN
            logger.warning("Formation: LEADER %s LOST → formation BROKEN", drone_id)

            # Suggest a new leader (first live follower)
            candidate = self._find_live_follower(drone_id)
            if candidate:
                await self._broker.publish("ui_push", {
                    "type": "leader_suggestion",
                    "lost_leader": drone_id,
                    "suggested_leader": candidate,
                    "message": (
                        f"Leader {drone_id} lost. "
                        f"Suggest promoting {candidate} to leader."
                    ),
                    "auto_accept_after_s": 20.0,
                })
                # Simulator/operator confirms via /api/formation/leader endpoint
            else:
                await self._broker.publish("ui_push", {
                    "type": "alert",
                    "severity": "critical",
                    "message": f"Leader {drone_id} lost – no available replacement",
                })

        elif drone_id in f.follower_ids:
            f.follower_ids.remove(drone_id)
            f.offsets.pop(drone_id, None)
            f.integrity = FormationIntegrity.DEGRADED
            logger.warning("Formation: follower %s lost → DEGRADED", drone_id)
            await self._broker.publish("ui_push", {
                "type": "alert",
                "severity": "warning",
                "message": f"Formation DEGRADED: follower {drone_id} lost",
            })

        elif drone_id == f.relay_id:
            f.relay_id = None
            f.integrity = FormationIntegrity.DEGRADED
            logger.warning("Formation: relay %s lost → mesh range may be reduced", drone_id)
            await self._broker.publish("ui_push", {
                "type": "alert",
                "severity": "warning",
                "message": f"Relay {drone_id} lost – mesh coverage reduced",
            })

        await self._push_formation_update()

    # ------------------------------------------------------------------
    # Integrity monitor
    # ------------------------------------------------------------------

    async def run_integrity_monitor(self) -> None:
        logger.info("FormationManager integrity monitor running")
        while True:
            try:
                await asyncio.sleep(self.INTEGRITY_CHECK_INTERVAL_S)
                await self._push_formation_update()
            except asyncio.CancelledError:
                break

    # ------------------------------------------------------------------
    # Public state accessors
    # ------------------------------------------------------------------

    def get_formation(self) -> Dict[str, Any]:
        return self._formation.to_dict()

    def get_leader_id(self) -> Optional[str]:
        return self._formation.leader_id

    def get_relay_id(self) -> Optional[str]:
        return self._formation.relay_id

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _find_live_follower(self, exclude: str) -> Optional[str]:
        if self._fleet is None:
            return None
        for fid in self._formation.follower_ids:
            if fid == exclude:
                continue
            d = self._fleet.get_drone(fid)
            if d and not d.is_lost:
                return fid
        return None

    async def _push_formation_update(self) -> None:
        await self._broker.publish("ui_push", {
            "type": "formation_update",
            "formation": self._formation.to_dict(),
        })
