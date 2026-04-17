"""Protocol message schema tests."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import pytest
import time
from protocol.messages import (
    HeartbeatMessage,
    TelemetrySummaryMessage,
    MissionCommandMessage,
    SafetyOverrideMessage,
    ConflictWarningMessage,
    message_from_dict,
    Priority,
    DroneMode,
    DroneRole,
    AltitudeBand,
)


def test_heartbeat_fields():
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
    assert msg.msg_id is not None
    assert msg.timestamp > 0
    assert msg.priority == Priority.CONTROL
    assert msg.ack_required is False
    assert msg.ttl == 3.0


def test_message_not_expired():
    msg = HeartbeatMessage(
        source_id="DRONE-001",
        mode="idle", role="unassigned",
        battery_pct=100, altitude_m=0, lat=0, lon=0,
    )
    assert msg.is_expired() is False


def test_message_expired():
    msg = HeartbeatMessage(
        source_id="DRONE-001",
        mode="idle", role="unassigned",
        battery_pct=100, altitude_m=0, lat=0, lon=0,
        ttl=0.0,
    )
    import time; time.sleep(0.01)
    assert msg.is_expired() is True


def test_safety_override_priority():
    msg = SafetyOverrideMessage(
        source_id="GCS-001",
        target_id="DRONE-001",
        action="emergency_hold",
        reason="test",
        issued_by="operator",
    )
    assert msg.priority == Priority.EMERGENCY
    assert msg.ack_required is True


def test_mission_command_ack_required():
    msg = MissionCommandMessage(
        source_id="GCS-001",
        target_id="DRONE-001",
        command="takeoff",
    )
    assert msg.ack_required is True
    assert msg.priority == Priority.MISSION


def test_serialise_roundtrip():
    original = TelemetrySummaryMessage(
        source_id="DRONE-002",
        target_id="GCS-001",
        mode=DroneMode.MISSION,
        role=DroneRole.FOLLOWER,
        battery_pct=72.5,
        altitude_m=70.0,
        lat=28.616,
        lon=77.206,
        heading_deg=90.0,
        ground_speed_ms=5.0,
        altitude_band=AltitudeBand.MID,
        intent_state="nominal",
    )
    data = original.to_dict()
    recovered = message_from_dict(data)
    assert recovered.msg_id == original.msg_id
    assert recovered.source_id == original.source_id
    assert abs(recovered.battery_pct - 72.5) < 0.01


def test_conflict_warning_priority():
    msg = ConflictWarningMessage(
        source_id="GCS-001",
        target_id="DRONE-003",
        conflict_type="altitude",
        recommended_action="hold",
        severity="warning",
    )
    assert msg.priority == Priority.EMERGENCY


def test_broadcast_message():
    msg = MissionCommandMessage(
        source_id="GCS-001",
        broadcast=True,
        command="hold",
        ack_required=False,
    )
    assert msg.broadcast is True
    assert msg.target_id is None


def test_sequence_field():
    msg = HeartbeatMessage(
        source_id="DRONE-001",
        mode="idle", role="unassigned",
        battery_pct=100, altitude_m=0, lat=0, lon=0,
        sequence=42,
    )
    assert msg.sequence == 42
