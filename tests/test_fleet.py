"""Fleet Manager tests."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import asyncio
import pytest
import time

from broker.broker import MessageBroker
from services.fleet_manager.manager import FleetManager
from protocol.messages import HeartbeatMessage, DroneMode, DroneRole, AltitudeBand


@pytest.fixture
def event_loop():
    loop = asyncio.new_event_loop()
    yield loop
    loop.close()


def make_fleet():
    broker = MessageBroker()
    config = {
        "fleet": {
            "stale_timeout_s": 0.3,
            "lost_timeout_s": 0.6,
        }
    }
    fleet = FleetManager(broker, config)
    return broker, fleet


def test_register_drone():
    _, fleet = make_fleet()
    d = fleet.register_drone("DRONE-001", role=DroneRole.LEADER)
    assert d.drone_id == "DRONE-001"
    assert d.role == DroneRole.LEADER


def test_get_all_drones():
    _, fleet = make_fleet()
    fleet.register_drone("DRONE-001")
    fleet.register_drone("DRONE-002")
    assert len(fleet.get_all_drones()) == 2


def test_assign_role():
    _, fleet = make_fleet()
    fleet.register_drone("DRONE-001")
    fleet.assign_role("DRONE-001", DroneRole.RELAY)
    assert fleet.get_drone("DRONE-001").role == DroneRole.RELAY


def test_assign_sector():
    _, fleet = make_fleet()
    fleet.register_drone("DRONE-001")
    fleet.assign_sector("DRONE-001", "A")
    assert fleet.get_drone("DRONE-001").sector == "A"


@pytest.mark.asyncio
async def test_heartbeat_updates_state():
    broker, fleet = make_fleet()
    fleet.register_drone("DRONE-001")

    msg = HeartbeatMessage(
        source_id="DRONE-001",
        target_id="GCS-001",
        mode=DroneMode.MISSION,
        role=DroneRole.LEADER,
        battery_pct=85.0,
        altitude_m=42.0,
        lat=28.614,
        lon=77.209,
    )

    broker_task = asyncio.create_task(broker.run())
    await broker.publish("heartbeat", msg)
    await asyncio.sleep(0.05)
    broker.stop()
    broker_task.cancel()

    d = fleet.get_drone("DRONE-001")
    assert d.mode == DroneMode.MISSION
    assert abs(d.battery_pct - 85.0) < 0.1
    assert abs(d.altitude_m - 42.0) < 0.1
    assert d.is_stale is False
    assert d.is_lost is False


def test_fleet_dict_serialisable():
    import json
    _, fleet = make_fleet()
    fleet.register_drone("DRONE-001")
    d = fleet.get_fleet_dict()
    # Should not raise
    json.dumps(d)
