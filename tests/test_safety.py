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


@pytest.mark.asyncio
async def test_low_battery_warn_no_rtl():
    """Battery between warn and RTL threshold → warn alert, no RTL."""
    broker, fleet, safety = make_safety()

    d = fleet.register_drone("DRONE-001")
    d.mode = DroneMode.MISSION
    d.battery_pct = 15.0   # warn (< 20%) but above RTL (10%)

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert "DRONE-001" in safety._warn_issued
    assert "DRONE-001" not in safety._rtl_issued


@pytest.mark.asyncio
async def test_issue_hold_cooldown_suppressed():
    """Second issue_hold within cooldown window must be suppressed."""
    broker, fleet, safety = make_safety()
    fleet.register_drone("DRONE-001")

    sent = []
    async def capture(topic, msg):
        sent.append(msg)
    broker.subscribe("transport_out", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety.issue_hold("DRONE-001", "first")
    await asyncio.sleep(0.05)   # let broker deliver the first command
    first_count = len(sent)
    await safety.issue_hold("DRONE-001", "second within cooldown")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert first_count == 1
    assert len(sent) == 1, "Second hold within cooldown must not send a second command"


@pytest.mark.asyncio
async def test_degraded_network_hold_issued():
    """≥50 % of airborne fleet lost/stale → hold remaining live drones."""
    broker, fleet, safety = make_safety()

    d1 = fleet.register_drone("DRONE-001")
    d2 = fleet.register_drone("DRONE-002")
    d1.mode = "mission"; d1.is_lost = True
    d2.mode = "mission"

    hold_msgs = []
    async def capture(topic, msg):
        if hasattr(msg, "action") and msg.action == "emergency_hold":
            hold_msgs.append(msg)
    broker.subscribe("transport_out", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert len(hold_msgs) >= 1, "Expected hold for live drone under degraded network"


@pytest.mark.asyncio
async def test_degraded_network_below_threshold_no_hold():
    """<50 % lost → no degraded-network hold."""
    broker, fleet, safety = make_safety()

    d1 = fleet.register_drone("DRONE-001"); d1.mode = "mission"
    d2 = fleet.register_drone("DRONE-002"); d2.mode = "mission"
    d3 = fleet.register_drone("DRONE-003"); d3.mode = "mission"; d3.is_lost = True

    hold_msgs = []
    async def capture(topic, msg):
        if hasattr(msg, "action") and msg.action == "emergency_hold":
            hold_msgs.append(msg)
    broker.subscribe("transport_out", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety._evaluate_fleet()
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert len(hold_msgs) == 0, "No hold expected when <50% of fleet is lost"


@pytest.mark.asyncio
async def test_on_relay_lost_publishes_alert():
    broker, fleet, safety = make_safety()

    alerts = []
    async def capture(topic, data):
        if isinstance(data, dict) and data.get("type") == "alert":
            alerts.append(data)
    broker.subscribe("ui_push", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety.on_relay_lost("DRONE-003")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert any("Relay" in a.get("message", "") for a in alerts)


@pytest.mark.asyncio
async def test_on_formation_broken_publishes_critical():
    broker, fleet, safety = make_safety()

    alerts = []
    async def capture(topic, data):
        if isinstance(data, dict) and data.get("type") == "alert":
            alerts.append(data)
    broker.subscribe("ui_push", capture)

    broker_task = asyncio.create_task(broker.run())
    await safety.on_formation_broken("DRONE-001")
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    assert any(
        "BROKEN" in a.get("message", "") or "leader" in a.get("message", "").lower()
        for a in alerts
    )
