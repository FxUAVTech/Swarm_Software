"""Safety Engine – failsafe rule tests."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import asyncio
import pytest

from broker.broker import MessageBroker
from services.fleet_manager.manager import FleetManager, DroneState
from services.safety_engine.engine import SafetyEngine
from protocol.messages import DroneMode


def make_safety():
    broker = MessageBroker()
    config = {
        "fleet": {"stale_timeout_s": 5.0, "lost_timeout_s": 15.0},
        "safety": {
            "low_battery_warn_pct": 20.0,
            "low_battery_rtl_pct": 10.0,
            "ack_retry_count": 3,
            "ack_timeout_s": 3.0,
        },
    }
    fleet = FleetManager(broker, config)
    safety = SafetyEngine(broker, config, fleet_manager=fleet)
    return broker, fleet, safety


@pytest.mark.asyncio
async def test_low_battery_rtl_issued():
    broker, fleet, safety = make_safety()

    d = fleet.register_drone("DRONE-001")
    d.mode = DroneMode.MISSION
    d.battery_pct = 8.0   # below RTL threshold (10%)

    alerts = []
    async def capture(topic, data):
        if isinstance(data, dict) and data.get("type") == "alert":
            alerts.append(data)
    broker.subscribe("ui_push", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    # RTL should have been issued
    assert "DRONE-001" in safety._rtl_issued


@pytest.mark.asyncio
async def test_low_battery_rtl_idempotent():
    """Calling evaluate twice with same drone should not double-RTL."""
    broker, fleet, safety = make_safety()

    d = fleet.register_drone("DRONE-001")
    d.mode = DroneMode.MISSION
    d.battery_pct = 5.0

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await safety._evaluate_fleet()   # second call – must not re-issue
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    # Still only one entry
    assert safety._rtl_issued == {"DRONE-001"}


@pytest.mark.asyncio
async def test_warn_ok_battery():
    broker, fleet, safety = make_safety()

    d = fleet.register_drone("DRONE-001")
    d.mode = DroneMode.MISSION
    d.battery_pct = 85.0   # healthy

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert "DRONE-001" not in safety._rtl_issued
    assert "DRONE-001" not in safety._warn_issued


@pytest.mark.asyncio
async def test_emergency_hold_all_broadcast():
    broker, fleet, safety = make_safety()

    sent = []
    async def capture(topic, msg):
        sent.append((topic, msg))
    broker.subscribe("transport_out", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety.emergency_hold_all("test hold")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    transport_msgs = [m for t, m in sent if t == "transport_out"]
    assert len(transport_msgs) == 1
    assert transport_msgs[0].broadcast is True
    assert transport_msgs[0].action == "emergency_hold"


@pytest.mark.asyncio
async def test_drone_lost_triggers_rtl():
    broker, fleet, safety = make_safety()

    fleet.register_drone("DRONE-002")

    broker_task = asyncio.create_task(broker.run())
    await broker.publish("drone_lost", "DRONE-002")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert "DRONE-002" in safety._rtl_issued
