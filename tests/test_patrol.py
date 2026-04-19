"""
Tests for PatrolManager (Phase 2)

Coverage:
  - Zone creation and initial state
  - Drone assignment to zone
  - Coverage status tracking
  - Reassignment suggestion creation
  - Confirm reassignment (updates zone + publishes)
  - Dismiss suggestion
  - Drone-lost event triggers zone uncovered + suggestion
  - No replacement scenario
"""

import asyncio
import pytest
from unittest.mock import AsyncMock, MagicMock, call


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
        """Return last ui_push message, optionally filtered by type."""
        for topic, msg in reversed(self.published):
            if topic == "ui_push":
                if push_type is None or (isinstance(msg, dict) and msg.get("type") == push_type):
                    return msg
        return None


def make_drone(drone_id, is_lost=False, is_stale=False):
    d = MagicMock()
    d.drone_id = drone_id
    d.is_lost  = is_lost
    d.is_stale = is_stale
    return d


class FakeFleet:
    def __init__(self, drones):
        self._drones = {d.drone_id: d for d in drones}

    def get_all_drones(self):
        return list(self._drones.values())

    def get_drone(self, did):
        return self._drones.get(did)


# ---------------------------------------------------------------------------
# Fixtures
# ---------------------------------------------------------------------------

@pytest.fixture
def broker():
    return FakeBroker()


@pytest.fixture
def fleet():
    return FakeFleet([
        make_drone("DRONE-001"),
        make_drone("DRONE-002"),
        make_drone("DRONE-003"),
    ])


@pytest.fixture
def patrol(broker, fleet):
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from services.patrol_manager.manager import PatrolManager
    return PatrolManager(broker, {}, fleet_manager=fleet)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------

class TestZoneManagement:
    def test_default_zones_created(self, patrol):
        zones = patrol.get_all_zones()
        assert "ZONE_A" in zones
        assert "ZONE_B" in zones
        assert "ZONE_C" in zones

    def test_all_zones_start_unassigned(self, patrol):
        for z in patrol.get_all_zones().values():
            assert z["status"] == "unassigned"
            assert z["assigned_drone"] is None

    def test_assign_drone_to_zone(self, patrol):
        ok = patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        assert ok is True
        z = patrol.get_all_zones()["ZONE_A"]
        assert z["assigned_drone"] == "DRONE-001"
        assert z["status"] == "covered"

    def test_assign_returns_false_for_unknown_zone(self, patrol):
        ok = patrol.assign_drone_to_zone("DRONE-001", "ZONE_X")
        assert ok is False

    def test_reassign_drone_releases_old_zone(self, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_B")
        zones = patrol.get_all_zones()
        assert zones["ZONE_A"]["status"] == "unassigned"
        assert zones["ZONE_B"]["assigned_drone"] == "DRONE-001"

    def test_coverage_status(self, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        patrol.assign_drone_to_zone("DRONE-002", "ZONE_B")
        cov = patrol.get_coverage_status()
        assert cov["covered"] == 2
        assert cov["uncovered"] == 1
        assert cov["total_zones"] == 3
        assert cov["coverage_pct"] == pytest.approx(66.7, abs=0.2)


class TestReassignmentSuggestion:
    @pytest.mark.asyncio
    async def test_suggest_creates_suggestion(self, broker, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        sid = await patrol.suggest_reassignment("DRONE-001", "DRONE-002", "ZONE_A", "drone_lost")
        assert sid is not None
        suggestions = patrol.get_pending_suggestions()
        assert sid in suggestions
        assert suggestions[sid]["to_drone_id"] == "DRONE-002"

    @pytest.mark.asyncio
    async def test_suggest_publishes_ui_push(self, broker, patrol):
        await patrol.suggest_reassignment("DRONE-001", "DRONE-002", "ZONE_A")
        push = broker.last_push("reassignment_suggestion")
        assert push is not None
        assert push["from_drone"] == "DRONE-001"
        assert push["to_drone"] == "DRONE-002"

    @pytest.mark.asyncio
    async def test_confirm_reassignment(self, broker, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        sid = await patrol.suggest_reassignment("DRONE-001", "DRONE-002", "ZONE_A")

        ok = await patrol.confirm_reassignment(sid)
        assert ok is True

        # Zone should now show DRONE-002
        zone = patrol.get_all_zones()["ZONE_A"]
        assert zone["assigned_drone"] == "DRONE-002"
        assert zone["status"] == "covered"

        # Suggestion should be gone
        assert sid not in patrol.get_pending_suggestions()

        # SectorReassignmentMessage published to transport_out
        transport_msgs = [(t, m) for t, m in broker.published if t == "transport_out"]
        assert len(transport_msgs) >= 1

    @pytest.mark.asyncio
    async def test_confirm_unknown_suggestion_returns_false(self, patrol):
        ok = await patrol.confirm_reassignment("NONEXISTENT")
        assert ok is False

    @pytest.mark.asyncio
    async def test_dismiss_removes_suggestion(self, broker, patrol):
        sid = await patrol.suggest_reassignment("DRONE-001", "DRONE-002", "ZONE_A")
        assert sid in patrol.get_pending_suggestions()
        await patrol.dismiss_suggestion(sid)
        assert sid not in patrol.get_pending_suggestions()


class TestDroneLostEvent:
    @pytest.mark.asyncio
    async def test_drone_lost_marks_zone_uncovered(self, broker, fleet, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        await broker.fire("drone_lost", "DRONE-001")
        zone = patrol.get_all_zones()["ZONE_A"]
        assert zone["status"] == "uncovered"

    @pytest.mark.asyncio
    async def test_drone_lost_suggests_replacement(self, broker, fleet, patrol):
        patrol.assign_drone_to_zone("DRONE-001", "ZONE_A")
        await broker.fire("drone_lost", "DRONE-001")
        push = broker.last_push("reassignment_suggestion")
        assert push is not None
        assert push["from_drone"] == "DRONE-001"
        assert push["zone_id"] == "ZONE_A"

    @pytest.mark.asyncio
    async def test_drone_lost_no_zone_no_suggestion(self, broker, patrol):
        # DRONE-001 not assigned to any zone
        initial_count = len(broker.published)
        await broker.fire("drone_lost", "DRONE-001")
        # No new reassignment suggestion
        push = broker.last_push("reassignment_suggestion")
        assert push is None

    @pytest.mark.asyncio
    async def test_drone_lost_all_drones_unavailable(self, broker):
        """When all drones are lost, show warning instead of suggestion."""
        from services.patrol_manager.manager import PatrolManager
        dead_fleet = FakeFleet([
            make_drone("DRONE-001", is_lost=True),
            make_drone("DRONE-002", is_lost=True),
        ])
        dead_broker = FakeBroker()
        pm = PatrolManager(dead_broker, {}, fleet_manager=dead_fleet)
        pm.assign_drone_to_zone("DRONE-001", "ZONE_A")
        await dead_broker.fire("drone_lost", "DRONE-001")
        # Should publish a warning, not a suggestion
        warning = dead_broker.last_push("alert")
        assert warning is not None
        assert warning.get("severity") == "warning"


class TestZoneDict:
    def test_zone_to_dict_has_required_fields(self, patrol):
        zones = patrol.get_all_zones()
        for z in zones.values():
            for field in ["zone_id", "name", "sw_lat", "sw_lon", "ne_lat", "ne_lon",
                          "color", "assigned_drone", "status", "center"]:
                assert field in z, f"Missing field: {field}"

    def test_zone_center_is_midpoint(self, patrol):
        zones = patrol.get_all_zones()
        za = zones["ZONE_A"]
        expected_lat = (za["sw_lat"] + za["ne_lat"]) / 2
        expected_lon = (za["sw_lon"] + za["ne_lon"]) / 2
        assert za["center"][0] == pytest.approx(expected_lat, abs=1e-6)
        assert za["center"][1] == pytest.approx(expected_lon, abs=1e-6)
