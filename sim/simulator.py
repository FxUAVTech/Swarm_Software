"""
FxUAV Phase 1 Simulation Scenario

Runs 3 simulated drones + 1 GCS coordinator.

Scenario timeline:
  T+0   : All vehicle agents start, send heartbeats
  T+8   : Auto-launch sequence begins (5s spacing via launch queue)
  T+75  : DRONE-003 link killed → degraded-state demo
  T+90  : Operator can manually restore / RTL / land via UI

Drone layout (Delhi-area test coordinates):
  DRONE-001 : Sector A, Altitude Band LOW  (40m), SW patrol square
  DRONE-002 : Sector B, Altitude Band MID  (70m), NW patrol square
  DRONE-003 : Sector C, Altitude Band HIGH (100m), NE patrol square
"""

import asyncio
import logging
import time
from typing import Any, Dict, List

from vehicle_agent.agent import VehicleAgent
from protocol.messages import DroneRole, AltitudeBand

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Patrol polygons (small squares per sector, ~100 m sides)
# ---------------------------------------------------------------------------

# Centre: 28.6139, 77.2090
# 0.001 deg lat ≈ 111 m,  0.001 deg lon ≈ 98 m at this latitude

PATROL_ROUTES = {
    "DRONE-001": [   # SW sector
        {"lat": 28.6110, "lon": 77.2060},
        {"lat": 28.6120, "lon": 77.2060},
        {"lat": 28.6120, "lon": 77.2080},
        {"lat": 28.6110, "lon": 77.2080},
    ],
    "DRONE-002": [   # NW sector
        {"lat": 28.6160, "lon": 77.2060},
        {"lat": 28.6170, "lon": 77.2060},
        {"lat": 28.6170, "lon": 77.2080},
        {"lat": 28.6160, "lon": 77.2080},
    ],
    "DRONE-003": [   # NE sector
        {"lat": 28.6160, "lon": 77.2100},
        {"lat": 28.6170, "lon": 77.2100},
        {"lat": 28.6170, "lon": 77.2120},
        {"lat": 28.6160, "lon": 77.2120},
    ],
}

DRONE_CONFIG = [
    {
        "drone_id": "DRONE-001",
        "start_lat": 28.6110, "start_lon": 77.2060,
        "altitude_band": AltitudeBand.LOW,
        "sector": "A",
        "role": DroneRole.LEADER,
    },
    {
        "drone_id": "DRONE-002",
        "start_lat": 28.6165, "start_lon": 77.2060,
        "altitude_band": AltitudeBand.MID,
        "sector": "B",
        "role": DroneRole.FOLLOWER,
    },
    {
        "drone_id": "DRONE-003",
        "start_lat": 28.6165, "start_lon": 77.2100,
        "altitude_band": AltitudeBand.HIGH,
        "sector": "C",
        "role": DroneRole.RELAY,
    },
]


class Simulator:
    """Orchestrates the 3-drone Phase 1 demo scenario."""

    def __init__(
        self,
        transport_adapter,
        fleet_manager,
        mission_manager,
        collision_manager,
        safety_engine,
        broker,
        config: Dict[str, Any],
    ):
        self._transport = transport_adapter
        self._fleet     = fleet_manager
        self._mission   = mission_manager
        self._collision = collision_manager
        self._safety    = safety_engine
        self._broker    = broker
        sim_cfg         = config.get("simulation", {})
        self._auto_launch_delay  = sim_cfg.get("auto_launch_delay_s", 8.0)
        self._drop_drone         = sim_cfg.get("drop_drone", "DRONE-003")
        self._drop_at_s          = sim_cfg.get("drop_at_s", 75.0)
        self._agents: List[VehicleAgent] = []

    # ------------------------------------------------------------------
    # Build agents
    # ------------------------------------------------------------------

    def create_agents(self) -> List[VehicleAgent]:
        for cfg in DRONE_CONFIG:
            drone_id = cfg["drone_id"]

            # Register with transport
            self._transport.register_node(drone_id)

            # Register with fleet manager
            self._fleet.register_drone(
                drone_id,
                role=cfg["role"],
                altitude_band=cfg["altitude_band"],
                sector=cfg["sector"],
            )

            # Pre-assign altitude bands and sectors in collision manager
            snap = self._collision._snapshots.setdefault(
                drone_id,
                __import__(
                    "services.collision_manager.manager",
                    fromlist=["DroneSnapshot"],
                ).DroneSnapshot(drone_id)
            )
            snap.altitude_band = cfg["altitude_band"]
            self._collision.assign_sector(drone_id, cfg["sector"])

            # Create agent
            agent = VehicleAgent(
                drone_id=drone_id,
                transport=self._transport,
                start_lat=cfg["start_lat"],
                start_lon=cfg["start_lon"],
                altitude_band=cfg["altitude_band"],
                sector=cfg["sector"],
                role=cfg["role"],
                patrol_waypoints=PATROL_ROUTES[drone_id],
            )
            self._agents.append(agent)

        return self._agents

    # ------------------------------------------------------------------
    # Scenario runner
    # ------------------------------------------------------------------

    async def run_scenario(self) -> None:
        logger.info("Simulator scenario starting")
        start = time.monotonic()

        await asyncio.gather(
            self._auto_launch_sequence(start),
            self._node_drop_demo(start),
        )

    async def _auto_launch_sequence(self, start: float) -> None:
        """Launch drones one by one with launch queue spacing."""
        await asyncio.sleep(self._auto_launch_delay)
        logger.info("Simulator: auto-launch sequence starting")

        for cfg in DRONE_CONFIG:
            drone_id = cfg["drone_id"]
            logger.info("Simulator: requesting launch for %s", drone_id)

            can_launch, pos = self._collision.request_launch(drone_id)
            attempts = 0
            while not can_launch and attempts < 20:
                await asyncio.sleep(1.0)
                can_launch, pos = self._collision.request_launch(drone_id)
                attempts += 1

            if can_launch:
                self._collision.confirm_launched(drone_id)
                # ARM then TAKEOFF
                await self._mission.send_command(drone_id, "arm",     priority=1)
                await asyncio.sleep(0.5)
                await self._mission.send_command(drone_id, "takeoff", priority=1)
                logger.info("Simulator: %s LAUNCHED", drone_id)

                await self._broker.publish("ui_push", {
                    "type": "alert",
                    "severity": "info",
                    "message": f"{drone_id} LAUNCHED – climbing to {cfg['altitude_band']} band",
                })

                # Wait for next slot
                await asyncio.sleep(self._collision._launch_spacing_s)

    async def _node_drop_demo(self, start: float) -> None:
        """Simulate link loss on DRONE-003 to demo degraded-state behavior."""
        elapsed = time.monotonic() - start
        wait    = self._drop_at_s - elapsed
        if wait > 0:
            await asyncio.sleep(wait)

        logger.warning(
            "Simulator: DROPPING %s link (degraded-state demo)", self._drop_drone
        )
        self._transport.kill_node(self._drop_drone)

        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": (
                f"[DEMO] {self._drop_drone} link killed – "
                "observe degraded-state detection and safety response"
            ),
        })
