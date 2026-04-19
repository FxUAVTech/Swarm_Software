"""
Tests for FormationManager (Phase 2)

Coverage:
  - Set formation (SPREAD / LEADER_FOLLOW / RELAY_CHAIN)
  - Formation state dict fields
  - Change leader
  - Default offset computation
  - Custom offset storage
  - Drone-lost: leader lost → BROKEN + leader suggestion
  - Drone-lost: follower lost → DEGRADED, removed from followers
  - Drone-lost: relay lost → relay_id cleared, DEGRADED
  - Integrity monitor loop (smoke test)
  - _offset_position helper
"""

import asyncio
import math
import pytest
from unittest.mock import MagicMock


# ---------------------------------------------------------------------------
# Helpers / stubs
# ---------------------------------------------------------------------------

class FakeBroker:
    def __init__(self):
        self.published = []
        self._handlers = {}

    def subscribe(self, topic, handler):
        self._handlers.setdefault(topic, []).append(handler)

    async def publish(self, topic, msg):
        self.published.append((topic, msg))

    async def fire(self, topic, *args):
        for h in self._handlers.get(topic, []):
            if asyncio.iscoroutinefunction(h):
                await h(topic, *args)
            else:
                h(topic, *args)

    def last_push(self, push_type=None):
        for topic, msg in reversed(self.published):
            if topic == "ui_push":
                if push_type is None or (isinstance(msg, dict) and msg.get("type") == push_type):
                    return msg
        return None

    def last_formation_update(self):
        for topic, msg in reversed(self.published):
            if topic == "ui_push" and isinstance(msg, dict) and msg.get("type") == "formation_update":
                return msg.get("formation")
        return None


def make_drone(drone_id, lat=28.6139, lon=77.2090, altitude_m=50.0, is_lost=False):
    d = MagicMock()
    d.drone_id   = drone_id
    d.lat        = lat
    d.lon        = lon
    d.altitude_m = altitude_m
    d.is_lost    = is_lost
    return d


class FakeFleet:
    def __init__(self, drones):
        self._drones = {d.drone_id: d for d in drones}

    def get_all_drones(self):
        return list(self._drones.values())

    def get_drone(self, did):
        return self._drones.get(did)

    def assign_role(self, did, role):
        if did in self._drones:
            self._drones[did].role = role


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture
def broker():
    return FakeBroker()


@pytest.fixture
def fleet():
    return FakeFleet([
        make_drone("DRONE-001", lat=28.6105, lon=77.2055),
        make_drone("DRONE-002", lat=28.6160, lon=77.2055),
        make_drone("DRONE-003", lat=28.6160, lon=77.2105),
    ])


@pytest.fixture
def fm(broker, fleet):
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from services.formation_manager.manager import FormationManager
    return FormationManager(broker, {}, fleet_manager=fleet)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

class TestSetFormation:
    @pytest.mark.asyncio
    async def test_set_spread_formation(self, broker, fm):
        await fm.set_formation(
            formation_type="spread",
            leader_id="DRONE-001",
            follower_ids=["DRONE-002"],
            relay_id="DRONE-003",
        )
        f = fm.get_formation()
        assert f["formation_type"] == "spread"
        assert f["leader_id"] == "DRONE-001"
        assert "DRONE-002" in f["follower_ids"]
        assert f["relay_id"] == "DRONE-003"
        assert f["integrity"] == "intact"

    @pytest.mark.asyncio
    async def test_set_leader_follow_formation(self, broker, fm):
        await fm.set_formation(
            formation_type="leader_follow",
            leader_id="DRONE-001",
            follower_ids=["DRONE-002"],
            relay_id="DRONE-003",
            offsets={"DRONE-002": (0.0, 80.0, 0.0)},
        )
        f = fm.get_formation()
        assert f["formation_type"] == "leader_follow"
        assert f["offsets"]["DRONE-002"]["east_m"] == pytest.approx(80.0)

    @pytest.mark.asyncio
    async def test_default_offsets_assigned(self, broker, fm):
        """When no offsets given, followers get 50m × (i+1) east offset."""
        await fm.set_formation(
            formation_type="spread",
            leader_id="DRONE-001",
            follower_ids=["DRONE-002", "DRONE-003"],
        )
        f = fm.get_formation()
        assert f["offsets"]["DRONE-002"]["east_m"] == pytest.approx(50.0)
        assert f["offsets"]["DRONE-003"]["east_m"] == pytest.approx(100.0)

    @pytest.mark.asyncio
    async def test_set_formation_broadcasts_command(self, broker, fm):
        await fm.set_formation("spread", "DRONE-001", ["DRONE-002"])
        transport_msgs = [m for t, m in broker.published if t == "transport_out"]
        assert len(transport_msgs) >= 1

    @pytest.mark.asyncio
    async def test_set_formation_pushes_ui_update(self, broker, fm):
        await fm.set_formation("spread", "DRONE-001", ["DRONE-002"])
        update = broker.last_formation_update()
        assert update is not None
        assert update["leader_id"] == "DRONE-001"


class TestChangeLeader:
    @pytest.mark.asyncio
    async def test_change_leader_updates_state(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"], relay_id="DRONE-003")
        await fm.change_leader("DRONE-002")
        f = fm.get_formation()
        assert f["leader_id"] == "DRONE-002"

    @pytest.mark.asyncio
    async def test_change_leader_old_leader_becomes_follower(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"], relay_id="DRONE-003")
        await fm.change_leader("DRONE-002")
        f = fm.get_formation()
        # Old leader DRONE-001 should be in followers (not lost, not relay)
        assert "DRONE-001" in f["follower_ids"]

    @pytest.mark.asyncio
    async def test_change_leader_publishes_alert(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"])
        broker.published.clear()
        await fm.change_leader("DRONE-002")
        alert = broker.last_push("alert")
        assert alert is not None
        assert "LEADER" in alert["message"]


class TestDroneLossIntegrity:
    @pytest.mark.asyncio
    async def test_leader_lost_breaks_formation(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"], relay_id="DRONE-003")
        await broker.fire("drone_lost", "DRONE-001")
        f = fm.get_formation()
        assert f["integrity"] == "broken"

    @pytest.mark.asyncio
    async def test_leader_lost_suggests_promotion(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"], relay_id="DRONE-003")
        await broker.fire("drone_lost", "DRONE-001")
        push = broker.last_push("leader_suggestion")
        assert push is not None
        assert push["lost_leader"] == "DRONE-001"
        assert push["suggested_leader"] == "DRONE-002"

    @pytest.mark.asyncio
    async def test_follower_lost_degrades_formation(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002", "DRONE-003"])
        await broker.fire("drone_lost", "DRONE-002")
        f = fm.get_formation()
        assert f["integrity"] == "degraded"
        assert "DRONE-002" not in f["follower_ids"]

    @pytest.mark.asyncio
    async def test_relay_lost_degrades_formation(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"], relay_id="DRONE-003")
        await broker.fire("drone_lost", "DRONE-003")
        f = fm.get_formation()
        assert f["integrity"] == "degraded"
        assert f["relay_id"] is None

    @pytest.mark.asyncio
    async def test_unknown_drone_lost_no_change(self, broker, fm):
        await fm.set_formation("spread", "DRONE-001", ["DRONE-002"])
        await broker.fire("drone_lost", "DRONE-UNKNOWN")
        f = fm.get_formation()
        assert f["integrity"] == "intact"


class TestFormationDict:
    @pytest.mark.asyncio
    async def test_formation_dict_has_required_fields(self, broker, fm):
        await fm.set_formation("spread", "DRONE-001", ["DRONE-002"])
        f = fm.get_formation()
        for field in ["formation_type", "leader_id", "relay_id", "follower_ids", "integrity", "offsets"]:
            assert field in f, f"Missing field: {field}"

    @pytest.mark.asyncio
    async def test_offsets_dict_structure(self, broker, fm):
        await fm.set_formation("leader_follow", "DRONE-001", ["DRONE-002"],
                               offsets={"DRONE-002": (10.0, 20.0, 5.0)})
        f = fm.get_formation()
        off = f["offsets"]["DRONE-002"]
        assert off["north_m"] == pytest.approx(10.0)
        assert off["east_m"]  == pytest.approx(20.0)
        assert off["alt_m"]   == pytest.approx(5.0)


class TestOffsetPositionHelper:
    def test_north_offset(self):
        from services.formation_manager.manager import _offset_position, EARTH_RADIUS_M
        lat, lon = 28.6139, 77.2090
        new_lat, new_lon = _offset_position(lat, lon, 100.0, 0.0)
        # 100m north should increase lat by ~0.0009 degrees
        delta_m = (new_lat - lat) * (math.pi / 180) * EARTH_RADIUS_M
        assert delta_m == pytest.approx(100.0, abs=0.5)
        assert new_lon == pytest.approx(lon, abs=1e-7)

    def test_east_offset(self):
        from services.formation_manager.manager import _offset_position, EARTH_RADIUS_M
        lat, lon = 28.6139, 77.2090
        new_lat, new_lon = _offset_position(lat, lon, 0.0, 80.0)
        delta_m = (new_lon - lon) * (math.pi / 180) * EARTH_RADIUS_M * math.cos(math.radians(lat))
        assert delta_m == pytest.approx(80.0, abs=0.5)
        assert new_lat == pytest.approx(lat, abs=1e-7)


class TestIntegrityMonitor:
    @pytest.mark.asyncio
    async def test_integrity_monitor_pushes_update(self, broker, fm):
        """Monitor should push at least one formation_update within its interval."""
        from services.formation_manager.manager import FormationManager
        await fm.set_formation("spread", "DRONE-001", ["DRONE-002"])
        broker.published.clear()

        # Patch interval to near-zero for test speed
        fm.INTEGRITY_CHECK_INTERVAL_S = 0.05
        task = asyncio.create_task(fm.run_integrity_monitor())
        await asyncio.sleep(0.15)
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass

        updates = [m for t, m in broker.published
                   if t == "ui_push" and isinstance(m, dict) and m.get("type") == "formation_update"]
        assert len(updates) >= 1
