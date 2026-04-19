"""
FxUAV Phase 2 Simulation Scenario

Timeline:
  T+0   : All 3 vehicle agents start, heartbeating
  T+8   : Auto-launch sequence (5s spacing, launch queue)
  T+30  : Set SPREAD formation (each drone patrols its own zone)
  T+50  : Transition to LEADER_FOLLOW (DRONE-001 leads, DRONE-002 follows,
           DRONE-003 becomes relay)
  T+75  : DRONE-003 (relay) link killed → mesh coverage warning
  T+90  : Operator (auto) confirms reassignment → DRONE-002 stays as follower,
           relay role cleared
  T+100 : DRONE-001 (leader) link killed → formation BROKEN
  T+115 : Auto-suggest + auto-accept: DRONE-002 promoted to leader

Zones:
  ZONE_A → DRONE-001 (leader)
  ZONE_B → DRONE-002 (follower / then leader after T+115)
  ZONE_C → DRONE-003 (relay)
"""

import asyncio
import logging
import time
from typing import Any, Dict, List, Optional

from vehicle_agent.agent import VehicleAgent
from protocol.messages import DroneRole, AltitudeBand
from services.formation_manager.manager import FormationType

logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Patrol routes per drone (same as Phase 1 – each zone's square path)
# ---------------------------------------------------------------------------

PATROL_ROUTES = {
    "DRONE-001": [
        {"lat": 28.6105, "lon": 77.2055},
        {"lat": 28.6145, "lon": 77.2055},
        {"lat": 28.6145, "lon": 77.2095},
        {"lat": 28.6105, "lon": 77.2095},
    ],
    "DRONE-002": [
        {"lat": 28.6155, "lon": 77.2055},
        {"lat": 28.6195, "lon": 77.2055},
        {"lat": 28.6195, "lon": 77.2095},
        {"lat": 28.6155, "lon": 77.2095},
    ],
    "DRONE-003": [
        {"lat": 28.6155, "lon": 77.2105},
        {"lat": 28.6195, "lon": 77.2105},
        {"lat": 28.6195, "lon": 77.2145},
        {"lat": 28.6155, "lon": 77.2145},
    ],
}

DRONE_CONFIG = [
    {
        "drone_id": "DRONE-001",
        "start_lat": 28.6105, "start_lon": 77.2055,
        "altitude_band": AltitudeBand.LOW,
        "sector": "A",
        "role": DroneRole.LEADER,
        "zone_id": "ZONE_A",
    },
    {
        "drone_id": "DRONE-002",
        "start_lat": 28.6160, "start_lon": 77.2055,
        "altitude_band": AltitudeBand.MID,
        "sector": "B",
        "role": DroneRole.FOLLOWER,
        "zone_id": "ZONE_B",
    },
    {
        "drone_id": "DRONE-003",
        "start_lat": 28.6160, "start_lon": 77.2105,
        "altitude_band": AltitudeBand.HIGH,
        "sector": "C",
        "role": DroneRole.RELAY,
        "zone_id": "ZONE_C",
    },
]


class Simulator:
    """Orchestrates the Phase 2 demo scenario."""

    def __init__(
        self,
        transport_adapter,
        fleet_manager,
        mission_manager,
        collision_manager,
        safety_engine,
        patrol_manager,
        formation_manager,
        broker,
        config: Dict[str, Any],
    ):
        self._transport    = transport_adapter
        self._fleet        = fleet_manager
        self._mission      = mission_manager
        self._collision    = collision_manager
        self._safety       = safety_engine
        self._patrol       = patrol_manager
        self._formation    = formation_manager
        self._broker       = broker
        sim_cfg            = config.get("simulation", {})
        self._auto_launch_delay = sim_cfg.get("auto_launch_delay_s", 8.0)
        self._agents: List[VehicleAgent] = []

    # ------------------------------------------------------------------
    # Build agents
    # ------------------------------------------------------------------

    def create_agents(self) -> List[VehicleAgent]:
        for cfg in DRONE_CONFIG:
            drone_id = cfg["drone_id"]
            self._transport.register_node(drone_id)

            self._fleet.register_drone(
                drone_id,
                role=cfg["role"],
                altitude_band=cfg["altitude_band"],
                sector=cfg["sector"],
            )

            # Pre-assign altitude bands + sectors in collision manager
            from services.collision_manager.manager import DroneSnapshot
            snap = self._collision._snapshots.setdefault(drone_id, DroneSnapshot(drone_id))
            snap.altitude_band = cfg["altitude_band"]
            self._collision.assign_sector(drone_id, cfg["sector"])

            # Assign patrol zones
            self._patrol.assign_drone_to_zone(drone_id, cfg["zone_id"])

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
        logger.info("Simulator Phase 2 scenario starting")
        start = time.monotonic()

        # Push initial zone state to UI
        await self._patrol.push_initial_zones()

        await asyncio.gather(
            self._launch_sequence(),
            self._formation_transitions(start),
            self._node_drop_sequence(start),
        )

    # ------------------------------------------------------------------
    # Auto-launch (same as Phase 1, with launch queue)
    # ------------------------------------------------------------------

    async def _launch_sequence(self) -> None:
        await asyncio.sleep(self._auto_launch_delay)
        logger.info("Simulator: auto-launch sequence starting")

        for cfg in DRONE_CONFIG:
            drone_id = cfg["drone_id"]
            can_launch, pos = self._collision.request_launch(drone_id)
            attempts = 0
            while not can_launch and attempts < 20:
                await asyncio.sleep(1.0)
                can_launch, pos = self._collision.request_launch(drone_id)
                attempts += 1

            if can_launch:
                self._collision.confirm_launched(drone_id)
                await self._mission.send_command(drone_id, "arm",     priority=1)
                await asyncio.sleep(0.3)
                await self._mission.send_command(drone_id, "takeoff", priority=1)
                logger.info("Simulator: %s LAUNCHED (band=%s)", drone_id, cfg["altitude_band"])
                await self._broker.publish("ui_push", {
                    "type": "alert",
                    "severity": "info",
                    "message": f"{drone_id} LAUNCHED → {cfg['altitude_band']} band, zone {cfg['zone_id']}",
                })
                await asyncio.sleep(self._collision._launch_spacing_s)

    # ------------------------------------------------------------------
    # Formation transitions
    # ------------------------------------------------------------------

    async def _formation_transitions(self, start: float) -> None:
        # T+30: Set SPREAD formation (each drone patrols independently)
        await asyncio.sleep(30.0)
        logger.info("Simulator: setting SPREAD formation")
        await self._formation.set_formation(
            formation_type=FormationType.SPREAD,
            leader_id="DRONE-001",
            follower_ids=["DRONE-002"],
            relay_id="DRONE-003",
        )
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": "Formation: SPREAD – drones patrolling independent zones",
        })

        # T+50: Transition to LEADER_FOLLOW
        await asyncio.sleep(20.0)
        logger.info("Simulator: transitioning to LEADER_FOLLOW formation")
        await self._formation.set_formation(
            formation_type=FormationType.LEADER_FOLLOW,
            leader_id="DRONE-001",
            follower_ids=["DRONE-002"],
            relay_id="DRONE-003",
            offsets={"DRONE-002": (0.0, 80.0, 0.0)},   # 80m east of leader
        )
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": "Formation: LEADER_FOLLOW – DRONE-002 following DRONE-001 at 80m offset. DRONE-003 is relay.",
        })

    # ------------------------------------------------------------------
    # Node drop / leader loss demos
    # ------------------------------------------------------------------

    async def _node_drop_sequence(self, start: float) -> None:
        # T+75: Drop DRONE-003 (relay) link
        await asyncio.sleep(75.0)
        logger.warning("Simulator: DROPPING DRONE-003 (relay) link")
        self._transport.kill_node("DRONE-003")
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": "[DEMO] DRONE-003 relay link killed – observe mesh coverage warning",
        })

        # T+100: Drop DRONE-001 (leader) link → formation BROKEN
        await asyncio.sleep(25.0)
        logger.warning("Simulator: DROPPING DRONE-001 (leader) link → formation BROKEN")
        self._transport.kill_node("DRONE-001")
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": "[DEMO] DRONE-001 leader link killed – formation BROKEN. Watch for leader suggestion.",
        })

        # T+115: Auto-accept leader suggestion → DRONE-002 promoted
        await asyncio.sleep(15.0)
        logger.info("Simulator: auto-promoting DRONE-002 to leader (demo)")
        await self._formation.change_leader("DRONE-002")
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": "[DEMO] DRONE-002 promoted to LEADER – formation reformed with 1 active drone",
        })

        # T+130: Trigger a corridor conflict for reroute suggestion demo
        await asyncio.sleep(15.0)
        logger.info("Simulator: triggering corridor reservation conflict demo")
        # DRONE-002 reserves a corridor
        self._collision.reserve_corridor(
            drone_id="DRONE-002",
            corridor_id="demo-corr-001",
            center_lat=28.6155,
            center_lon=28.6155,  # note: intentionally close to trigger overlap
            radius_m=40.0,
            altitude_band=AltitudeBand.MID,
            duration_s=30.0,
        )
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "info",
            "message": "[DEMO] Phase 2 scenario complete. All features demonstrated.",
        })
        await self._broker.publish("ui_push", {
            "type": "corridor_update",
            "corridors": self._collision.get_corridors(),
        })
