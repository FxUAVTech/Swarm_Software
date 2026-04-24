"""
Fault injection tests.

Simulates real-world failure scenarios:
  - Node kill (100% packet loss) -> transport reports degraded link
  - Drone goes stale then lost   -> broker publishes drone_lost
  - Relay loss                   -> formation DEGRADED + warning alert
  - Leader loss                  -> formation BROKEN + leader suggestion
  - Multi-node loss              -> degraded-network hold policy fires
  - Transport restore            -> loss resets to base rate
"""

import sys
import os
import asyncio
import time
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from broker.broker import MessageBroker
from services.transport_adapter.adapter import TransportAdapter
from services.fleet_manager.manager import FleetManager
from services.safety_engine.engine import SafetyEngine
from services.formation_manager.manager import FormationManager
from protocol.messages import DroneMode, DroneRole

_CONFIG = {
    "transport": {
        "packet_loss_pct": 0.0,
        "mean_latency_ms": 5,
        "degraded_loss_threshold_pct": 40.0,
    },
    "fleet": {"stale_timeout_s": 0.3, "lost_timeout_s": 0.6},
    "safety": {
        "low_battery_warn_pct": 20.0,
        "low_battery_rtl_pct": 10.0,
        "ack_retry_count": 1,
        "ack_timeout_s": 0.5,
    },
    "gcs": {"position": {"lat": 28.6139, "lon": 77.2090}},
    "collision": {
        "altitude_bands": {
            "LOW":  {"min_m": 30, "max_m": 50},
            "MID":  {"min_m": 60, "max_m": 80},
            "HIGH": {"min_m": 90, "max_m": 110},
        },
        "min_horizontal_separation_m": 15.0,
        "launch_spacing_s": 5.0,
    },
}


# ---------------------------------------------------------------------------
# Node kill -> link degrades
# ---------------------------------------------------------------------------

def test_node_kill_sets_100pct_loss():
    broker    = MessageBroker()
    transport = TransportAdapter(broker, _CONFIG)
    transport.register_node("DRONE-001")

    transport.kill_node("DRONE-001")

    assert transport._nodes["DRONE-001"].loss_pct == 100.0


def test_restore_node_resets_loss():
    broker    = MessageBroker()
    transport = TransportAdapter(broker, _CONFIG)
    transport.register_node("DRONE-001")

    transport.kill_node("DRONE-001")
    transport.restore_node("DRONE-001")

    assert transport._nodes["DRONE-001"].loss_pct == pytest.approx(0.0, abs=0.1)


# ---------------------------------------------------------------------------
# Drone goes stale then lost
# ---------------------------------------------------------------------------

@pytest.mark.asyncio
async def test_drone_goes_lost_after_silence():
    """No heartbeat for lost_timeout_s -> drone_lost event published."""
    broker = MessageBroker()
    fleet  = FleetManager(broker, _CONFIG)
    fleet.register_drone("DRONE-001")

    # Back-date heartbeat so it looks like 1 s of silence (> 0.6 s lost threshold)
    fleet.get_drone("DRONE-001").last_heartbeat = time.monotonic() - 1.0

    lost_events = []
    async def on_lost(topic, data):
        lost_events.append(data)
    broker.subscribe("drone_lost", on_lost)

    broker_task  = asyncio.create_task(broker.run())
    monitor_task = asyncio.create_task(fleet.run_liveness_monitor())

    # Monitor polls every 1.0 s; wait long enough for at least one cycle
    await asyncio.sleep(1.5)

    monitor_task.cancel()
    broker.stop()
    broker_task.cancel()
    await asyncio.sleep(0.05)

    assert "DRONE-001" in lost_events


# ---------------------------------------------------------------------------
# Relay loss -> formation DEGRADED
# ---------------------------------------------------------------------------

@pytest.mark.asyncio
async def test_relay_loss_formation_degraded():
    broker = MessageBroker()
    fleet  = FleetManager(broker, _CONFIG)
    fleet.register_drone("DRONE-001", role=DroneRole.LEADER)
    fleet.register_drone("DRONE-002", role=DroneRole.FOLLOWER)
    fleet.register_drone("DRONE-003", role=DroneRole.RELAY)

    formation = FormationManager(broker, _CONFIG, fleet_manager=fleet)
    await formation.set_formation(
        formation_type="relay_chain",
        leader_id="DRONE-001",
        follower_ids=["DRONE-002"],
        relay_id="DRONE-003",
    )

    alerts = []
    async def on_push(topic, data):
        if isinstance(data, dict) and data.get("type") == "alert":
            alerts.append(data)
    broker.subscribe("ui_push", on_push)

    broker_task = asyncio.create_task(broker.run())
    await broker.publish("drone_lost", "DRONE-003")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert formation.get_formation()["integrity"] == "degraded"
    assert any("relay" in a.get("message", "").lower() or "Relay" in a.get("message", "")
               for a in alerts)


# ---------------------------------------------------------------------------
# Leader loss -> formation BROKEN + suggestion
# ---------------------------------------------------------------------------

@pytest.mark.asyncio
async def test_leader_loss_formation_broken_with_suggestion():
    broker = MessageBroker()
    fleet  = FleetManager(broker, _CONFIG)
    fleet.register_drone("DRONE-001", role=DroneRole.LEADER)
    fleet.register_drone("DRONE-002", role=DroneRole.FOLLOWER)

    formation = FormationManager(broker, _CONFIG, fleet_manager=fleet)
    await formation.set_formation(
        formation_type="leader_follow",
        leader_id="DRONE-001",
        follower_ids=["DRONE-002"],
    )

    suggestions = []
    async def on_push(topic, data):
        if isinstance(data, dict) and data.get("type") == "leader_suggestion":
            suggestions.append(data)
    broker.subscribe("ui_push", on_push)

    broker_task = asyncio.create_task(broker.run())
    await broker.publish("drone_lost", "DRONE-001")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert formation.get_formation()["integrity"] == "broken"
    assert len(suggestions) == 1
    assert suggestions[0]["suggested_leader"] == "DRONE-002"


# ---------------------------------------------------------------------------
# Multi-node loss -> degraded-network hold
# ---------------------------------------------------------------------------

@pytest.mark.asyncio
async def test_multi_node_loss_triggers_hold():
    """>=50% airborne fleet lost -> SafetyEngine holds remaining live drones."""
    broker = MessageBroker()
    fleet  = FleetManager(broker, _CONFIG)

    d1 = fleet.register_drone("DRONE-001"); d1.mode = "mission"; d1.is_lost = True
    d2 = fleet.register_drone("DRONE-002"); d2.mode = "mission"

    safety = SafetyEngine(broker, _CONFIG, fleet_manager=fleet)

    holds = []
    async def on_transport(topic, msg):
        if hasattr(msg, "action") and msg.action == "emergency_hold":
            holds.append(msg)
    broker.subscribe("transport_out", on_transport)

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert len(holds) >= 1
