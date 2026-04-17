"""
FxUAV Fleet Manager (Phase 1)

Authoritative registry of all drones in the fleet.

Maintains per-drone state:
  id, role, mode, battery, position, altitude_band, sector,
  last_heartbeat_time, link_quality, current_mission_id

Responsibilities:
  • Process heartbeats → update state, update last-seen
  • Process telemetry summaries → update detailed state
  • Liveness monitor → publish stale / lost alerts
  • Role assignment API
  • Sector assignment API
  • Publish topology updates to UI (mesh visibility)
"""

import asyncio
import logging
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

from protocol.messages import (
    HeartbeatMessage,
    TelemetrySummaryMessage,
    TopologyUpdateMessage,
    EventLogMessage,
    DroneRole,
    DroneMode,
    AltitudeBand,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Data model
# ---------------------------------------------------------------------------

@dataclass
class DroneState:
    drone_id: str
    role: str = DroneRole.UNASSIGNED
    mode: str = DroneMode.IDLE
    battery_pct: float = 100.0
    lat: float = 0.0
    lon: float = 0.0
    altitude_m: float = 0.0
    altitude_band: str = AltitudeBand.NONE
    heading_deg: float = 0.0
    ground_speed_ms: float = 0.0
    sector: Optional[str] = None
    intent_state: str = "nominal"
    immediate_hazard: bool = False
    mission_leg: Optional[int] = None
    current_mission_id: Optional[str] = None
    # Link / liveness
    last_heartbeat: float = 0.0      # monotonic
    last_telemetry: float = 0.0      # monotonic
    link_quality: float = 1.0        # 0–1
    rssi: int = -70
    packet_loss_pct: float = 0.0
    relay_path: List[str] = field(default_factory=list)
    # Status flags
    is_stale: bool = False
    is_lost: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "drone_id": self.drone_id,
            "role": self.role,
            "mode": self.mode,
            "battery_pct": round(self.battery_pct, 1),
            "lat": self.lat,
            "lon": self.lon,
            "altitude_m": round(self.altitude_m, 1),
            "altitude_band": self.altitude_band,
            "heading_deg": round(self.heading_deg, 1),
            "ground_speed_ms": round(self.ground_speed_ms, 2),
            "sector": self.sector,
            "intent_state": self.intent_state,
            "immediate_hazard": self.immediate_hazard,
            "mission_leg": self.mission_leg,
            "current_mission_id": self.current_mission_id,
            "last_heartbeat": self.last_heartbeat,
            "link_quality": round(self.link_quality, 3),
            "rssi": self.rssi,
            "packet_loss_pct": round(self.packet_loss_pct, 1),
            "relay_path": self.relay_path,
            "is_stale": self.is_stale,
            "is_lost": self.is_lost,
        }


# ---------------------------------------------------------------------------
# Fleet Manager
# ---------------------------------------------------------------------------

class FleetManager:
    """
    Manages the authoritative fleet state.

    Does NOT hold references to transport or other services.
    Communicates only through the broker.
    """

    def __init__(self, broker, config: Dict[str, Any], transport=None):
        self._broker = broker
        self._transport = transport
        fleet_cfg = config.get("fleet", {})
        self._stale_timeout: float = fleet_cfg.get("stale_timeout_s", 5.0)
        self._lost_timeout: float = fleet_cfg.get("lost_timeout_s", 15.0)

        self._drones: Dict[str, DroneState] = {}
        self._ui_callbacks: List[Callable] = []

        # Subscribe to incoming messages
        broker.subscribe("heartbeat", self._on_heartbeat)
        broker.subscribe("telemetry_summary", self._on_telemetry)
        broker.subscribe("event_log", self._on_event_log)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def register_drone(
        self,
        drone_id: str,
        role: str = DroneRole.UNASSIGNED,
        altitude_band: str = AltitudeBand.NONE,
        sector: Optional[str] = None,
    ) -> DroneState:
        if drone_id not in self._drones:
            state = DroneState(
                drone_id=drone_id,
                role=role,
                altitude_band=altitude_band,
                sector=sector,
            )
            self._drones[drone_id] = state
            logger.info("Fleet: registered drone %s (role=%s band=%s sector=%s)",
                        drone_id, role, altitude_band, sector)
        return self._drones[drone_id]

    def get_drone(self, drone_id: str) -> Optional[DroneState]:
        return self._drones.get(drone_id)

    def get_all_drones(self) -> List[DroneState]:
        return list(self._drones.values())

    def get_fleet_dict(self) -> Dict[str, Dict]:
        return {did: d.to_dict() for did, d in self._drones.items()}

    def assign_role(self, drone_id: str, role: str) -> bool:
        d = self._drones.get(drone_id)
        if d:
            d.role = role
            logger.info("Fleet: %s role → %s", drone_id, role)
            try:
                asyncio.get_running_loop().create_task(self._push_fleet_update())
            except RuntimeError:
                pass   # no event loop running (e.g. unit tests)
            return True
        return False

    def assign_sector(self, drone_id: str, sector: str) -> bool:
        d = self._drones.get(drone_id)
        if d:
            d.sector = sector
            logger.info("Fleet: %s sector → %s", drone_id, sector)
            return True
        return False

    def set_mission(self, drone_id: str, mission_id: Optional[str]) -> None:
        d = self._drones.get(drone_id)
        if d:
            d.current_mission_id = mission_id

    def update_link_health(
        self, drone_id: str, health: Dict[str, Any]
    ) -> None:
        d = self._drones.get(drone_id)
        if d:
            d.link_quality = health.get("link_quality", d.link_quality)
            d.packet_loss_pct = health.get("packet_loss_pct", d.packet_loss_pct)
            d.rssi = health.get("rssi", d.rssi)

    # ------------------------------------------------------------------
    # Broker handlers
    # ------------------------------------------------------------------

    async def _on_heartbeat(self, topic: str, msg: HeartbeatMessage) -> None:
        drone_id = msg.source_id
        d = self._drones.get(drone_id)
        if d is None:
            d = self.register_drone(drone_id)

        now = time.monotonic()
        was_lost = d.is_lost
        was_stale = d.is_stale

        d.mode = msg.mode
        d.role = msg.role
        d.battery_pct = msg.battery_pct
        d.altitude_m = msg.altitude_m
        d.lat = msg.lat
        d.lon = msg.lon
        d.last_heartbeat = now
        d.is_stale = False
        d.is_lost = False

        if msg.rssi is not None:
            d.rssi = msg.rssi
        if msg.link_quality is not None:
            d.link_quality = msg.link_quality

        if was_lost or was_stale:
            logger.info("Fleet: %s RECOVERED (was %s)",
                        drone_id, "lost" if was_lost else "stale")
            await self._broker.publish("ui_push", {
                "type": "alert",
                "severity": "info",
                "message": f"{drone_id} link recovered",
            })

        await self._push_fleet_update()

    async def _on_telemetry(self, topic: str, msg: TelemetrySummaryMessage) -> None:
        drone_id = msg.source_id
        d = self._drones.get(drone_id)
        if d is None:
            return

        d.mode = msg.mode
        d.role = msg.role
        d.battery_pct = msg.battery_pct
        d.altitude_m = msg.altitude_m
        d.lat = msg.lat
        d.lon = msg.lon
        d.heading_deg = msg.heading_deg
        d.ground_speed_ms = msg.ground_speed_ms
        d.altitude_band = msg.altitude_band
        d.intent_state = msg.intent_state
        d.immediate_hazard = msg.immediate_hazard
        d.mission_leg = msg.mission_leg
        d.last_telemetry = time.monotonic()

        if msg.protected_sector:
            d.sector = msg.protected_sector

        await self._push_fleet_update()

    async def _on_event_log(self, topic: str, data: Any) -> None:
        # Update mission assignment from mission_manager events
        if isinstance(data, dict) and data.get("event_type") == "mission_assigned":
            self.set_mission(data.get("drone_id"), data.get("mission_id"))

    # ------------------------------------------------------------------
    # Liveness monitor
    # ------------------------------------------------------------------

    async def run_liveness_monitor(self) -> None:
        logger.info("FleetManager liveness monitor running")
        while True:
            try:
                await asyncio.sleep(1.0)
                now = time.monotonic()
                topology_dirty = False

                for drone_id, d in self._drones.items():
                    if d.last_heartbeat == 0.0:
                        continue

                    age = now - d.last_heartbeat

                    if age > self._lost_timeout and not d.is_lost:
                        d.is_lost = True
                        d.is_stale = True
                        d.mode = DroneMode.LOST
                        logger.warning("Fleet: %s LOST (no heartbeat for %.1fs)",
                                       drone_id, age)
                        await self._broker.publish("ui_push", {
                            "type": "alert",
                            "severity": "critical",
                            "message": f"{drone_id} LINK LOST – degraded state",
                            "drone_id": drone_id,
                        })
                        await self._broker.publish("drone_lost", drone_id)
                        topology_dirty = True

                    elif age > self._stale_timeout and not d.is_stale:
                        d.is_stale = True
                        logger.warning("Fleet: %s STALE (no heartbeat for %.1fs)",
                                       drone_id, age)
                        await self._broker.publish("ui_push", {
                            "type": "alert",
                            "severity": "warning",
                            "message": f"{drone_id} heartbeat stale ({age:.0f}s)",
                            "drone_id": drone_id,
                        })
                        topology_dirty = True

                if topology_dirty:
                    await self._push_topology_update()

            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.error("Liveness monitor error: %s", exc, exc_info=True)

    # ------------------------------------------------------------------
    # UI push helpers
    # ------------------------------------------------------------------

    async def _push_fleet_update(self) -> None:
        await self._broker.publish("ui_push", {
            "type": "fleet_update",
            "drones": self.get_fleet_dict(),
        })

    async def _push_topology_update(self) -> None:
        health: Dict[str, Any] = {}
        loss: Dict[str, float] = {}
        last_seen: Dict[str, float] = {}
        degraded: List[str] = []

        if self._transport:
            all_health = self._transport.get_all_node_health()
            for nid, h in all_health.items():
                loss[nid] = h.get("packet_loss_pct", 0.0)
                last_seen[nid] = h.get("last_heard", 0.0)
                if h.get("is_degraded", False):
                    degraded.append(nid)

        msg = TopologyUpdateMessage(
            source_id="GCS-001",
            broadcast=True,
            nodes=list(self._drones.keys()),
            degraded_links=degraded,
            last_seen=last_seen,
            packet_loss=loss,
        )
        await self._broker.publish("topology_update", msg)
        await self._broker.publish("ui_push", {
            "type": "topology_update",
            "nodes": list(self._drones.keys()),
            "degraded_links": degraded,
            "last_seen": last_seen,
            "packet_loss": loss,
        })

    async def push_periodic_topology(self, interval_s: float = 5.0) -> None:
        """Periodically push topology updates to the UI."""
        while True:
            try:
                await asyncio.sleep(interval_s)
                await self._push_topology_update()
            except asyncio.CancelledError:
                break
