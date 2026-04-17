"""
FxUAV P900 Mesh Swarm System – Phase 1 Entry Point

Starts all services, the 3-drone simulator, and the operator UI web server.

Run:
    pip install -r requirements.txt
    python main.py

Open browser at:
    http://localhost:8080
"""

import asyncio
import logging
import os
import sys

import uvicorn
import yaml

# Add project root to path so all packages are importable
sys.path.insert(0, os.path.dirname(__file__))

from broker.broker import MessageBroker
from services.transport_adapter.adapter import TransportAdapter
from services.fleet_manager.manager import FleetManager
from services.mission_manager.manager import MissionManager
from services.collision_manager.manager import CollisionManager
from services.safety_engine.engine import SafetyEngine
from sim.simulator import Simulator
from ui.server import create_app

# ---------------------------------------------------------------------------
# Logging
# ---------------------------------------------------------------------------

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)-8s %(name)-35s %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("main")


# ---------------------------------------------------------------------------
# Load config
# ---------------------------------------------------------------------------

def load_config(path: str = "config/config.yaml") -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

async def main() -> None:
    config = load_config()
    logger.info("═══════════════════════════════════════════════════")
    logger.info("  FxUAV P900 Mesh Swarm GCS – Phase 1")
    logger.info("  %s", config["system"]["name"])
    logger.info("═══════════════════════════════════════════════════")

    # ── 1. Message Broker ──────────────────────────────────────────
    broker = MessageBroker()

    # ── 2. Transport Adapter ───────────────────────────────────────
    transport = TransportAdapter(broker, config)

    # ── 3. Fleet Manager ───────────────────────────────────────────
    fleet = FleetManager(broker, config, transport=transport)

    # ── 4. Mission Manager ─────────────────────────────────────────
    mission = MissionManager(broker, config)

    # ── 5. Collision Manager ───────────────────────────────────────
    collision = CollisionManager(broker, config, fleet_manager=fleet)

    # ── 6. Safety Engine ───────────────────────────────────────────
    safety = SafetyEngine(broker, config, fleet_manager=fleet)

    # ── 7. Simulator ───────────────────────────────────────────────
    sim = Simulator(
        transport_adapter=transport,
        fleet_manager=fleet,
        mission_manager=mission,
        collision_manager=collision,
        safety_engine=safety,
        broker=broker,
        config=config,
    )
    agents = sim.create_agents()

    # ── 8. FastAPI app ─────────────────────────────────────────────
    static_dir = os.path.join(os.path.dirname(__file__), "ui", "static")
    app = create_app(
        broker=broker,
        fleet_manager=fleet,
        mission_manager=mission,
        safety_engine=safety,
        collision_manager=collision,
        transport_adapter=transport,
        static_dir=static_dir,
    )

    ui_config = config.get("ui", {})
    server_config = uvicorn.Config(
        app=app,
        host=ui_config.get("host", "0.0.0.0"),
        port=ui_config.get("port", 8080),
        log_level="warning",
        ws_ping_interval=20,
        ws_ping_timeout=10,
    )
    server = uvicorn.Server(server_config)

    logger.info("Operator UI → http://localhost:%d", ui_config.get("port", 8080))
    logger.info("Starting all services…")

    # ── 9. Run everything concurrently ─────────────────────────────
    await asyncio.gather(
        broker.run(),
        transport.run(),
        fleet.run_liveness_monitor(),
        fleet.push_periodic_topology(interval_s=4.0),
        collision.run_evaluation_loop(interval_s=1.0),
        safety.run_safety_loop(interval_s=2.0),
        *[agent.run() for agent in agents],
        sim.run_scenario(),
        server.serve(),
    )


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        logger.info("GCS shutdown by operator")
