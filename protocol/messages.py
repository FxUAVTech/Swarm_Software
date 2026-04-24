"""
FxUAV Swarm Protocol – Message Definitions (Phase 1 + Phase 2)

Every message on the P900 mesh carries:
  msg_id, source_id, target_id/broadcast, timestamp, priority, ttl, ack_required

Priority levels (lower value = higher priority):
  EMERGENCY=0, CONTROL=1, MISSION=2, TELEMETRY_SUMMARY=3, DIAGNOSTICS=4

Messages are idempotent by design: retries will not cause unsafe repeated actions.
"""

import uuid
from datetime import datetime, timezone
from enum import IntEnum
from typing import Any, Dict, List, Optional, Union
from pydantic import BaseModel, Field


# ---------------------------------------------------------------------------
# Enumerations
# ---------------------------------------------------------------------------

class Priority(IntEnum):
    EMERGENCY = 0
    CONTROL = 1
    MISSION = 2
    TELEMETRY_SUMMARY = 3
    DIAGNOSTICS = 4


class MessageClass(str):
    HEARTBEAT = "heartbeat"
    TELEMETRY_SUMMARY = "telemetry_summary"
    MISSION_COMMAND = "mission_command"
    MISSION_ACK = "mission_ack"
    ROLE_CHANGE = "role_change"
    CONFLICT_WARNING = "conflict_warning"
    SAFETY_OVERRIDE = "safety_override"
    EVENT_LOG = "event_log"
    TOPOLOGY_UPDATE = "topology_update"


class DroneRole(str):
    LEADER = "leader"
    FOLLOWER = "follower"
    RELAY = "relay"
    RESERVE = "reserve"
    UNASSIGNED = "unassigned"


class DroneMode(str):
    IDLE = "idle"
    ARMED = "armed"
    TAKING_OFF = "taking_off"
    MISSION = "mission"
    HOLD = "hold"
    RETURNING = "returning"
    LANDING = "landing"
    LANDED = "landed"
    EMERGENCY = "emergency"
    LOST = "lost"


class IntentState(str):
    NOMINAL = "nominal"
    ASCENDING = "ascending"
    DESCENDING = "descending"
    HOLDING = "holding"
    RETURNING = "returning"
    LANDING = "landing"
    CONFLICT_AVOIDING = "conflict_avoiding"


class AltitudeBand(str):
    LOW = "LOW"
    MID = "MID"
    HIGH = "HIGH"
    NONE = "NONE"


# ---------------------------------------------------------------------------
# Base message – every mesh message inherits from this
# ---------------------------------------------------------------------------

def _utc_ts() -> float:
    return datetime.now(timezone.utc).timestamp()


SCHEMA_VERSION = "2.0"


class BaseMessage(BaseModel):
    schema_version: str = SCHEMA_VERSION   # bump when wire format changes
    msg_id: str = Field(default_factory=lambda: str(uuid.uuid4()))
    msg_class: str
    source_id: str
    target_id: Optional[str] = None   # None means broadcast
    broadcast: bool = False
    timestamp: float = Field(default_factory=_utc_ts)
    priority: int = Priority.MISSION
    ttl: float = 30.0                 # seconds; receiver must discard if expired
    ack_required: bool = False
    sequence: int = 0                 # monotonic per source; used for idempotency

    def is_expired(self) -> bool:
        return (_utc_ts() - self.timestamp) > self.ttl

    def to_dict(self) -> Dict[str, Any]:
        return self.model_dump()

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "BaseMessage":
        return cls.model_validate(data)


# ---------------------------------------------------------------------------
# Heartbeat  (drone → GCS, 1 Hz)
# ---------------------------------------------------------------------------

class HeartbeatMessage(BaseMessage):
    msg_class: str = "heartbeat"
    priority: int = Priority.CONTROL
    ack_required: bool = False
    ttl: float = 3.0

    mode: str                   # DroneMode
    role: str                   # DroneRole
    battery_pct: float
    altitude_m: float
    lat: float
    lon: float
    rssi: Optional[int] = None
    link_quality: Optional[float] = None   # 0.0–1.0


# ---------------------------------------------------------------------------
# Telemetry Summary  (drone → GCS, 0.5 Hz – rate-limited compact state)
# ---------------------------------------------------------------------------

class TelemetrySummaryMessage(BaseMessage):
    msg_class: str = "telemetry_summary"
    priority: int = Priority.TELEMETRY_SUMMARY
    ack_required: bool = False
    ttl: float = 10.0

    mode: str
    role: str
    battery_pct: float
    altitude_m: float
    lat: float
    lon: float
    heading_deg: float
    ground_speed_ms: float
    altitude_band: str             # AltitudeBand
    mission_leg: Optional[int] = None
    intent_state: str = "nominal"  # IntentState
    protected_sector: Optional[str] = None
    immediate_hazard: bool = False
    rssi: Optional[int] = None
    link_quality: Optional[float] = None


# ---------------------------------------------------------------------------
# Mission Command  (GCS → drone)
# ---------------------------------------------------------------------------

class Waypoint(BaseModel):
    seq: int
    lat: float
    lon: float
    alt_m: float
    speed_ms: Optional[float] = None


class MissionCommandMessage(BaseMessage):
    msg_class: str = "mission_command"
    priority: int = Priority.MISSION
    ack_required: bool = True

    command: str            # hold | rtl | land | takeoff | pause | resume | abort
                            # | arm | disarm | goto_waypoint | upload_mission
    params: Dict[str, Any] = {}
    mission_id: Optional[str] = None
    waypoints: Optional[List[Waypoint]] = None


# ---------------------------------------------------------------------------
# Mission Ack  (drone → GCS)
# ---------------------------------------------------------------------------

class MissionAckMessage(BaseMessage):
    msg_class: str = "mission_ack"
    priority: int = Priority.MISSION
    ack_required: bool = False
    ttl: float = 15.0

    ack_for_msg_id: str
    accepted: bool
    reason: Optional[str] = None


# ---------------------------------------------------------------------------
# Role Change  (GCS → drone)
# ---------------------------------------------------------------------------

class RoleChangeMessage(BaseMessage):
    msg_class: str = "role_change"
    priority: int = Priority.CONTROL
    ack_required: bool = True

    new_role: str           # DroneRole
    reason: Optional[str] = None


# ---------------------------------------------------------------------------
# Conflict Warning  (CollisionManager → drone / UI)
# ---------------------------------------------------------------------------

class ConflictWarningMessage(BaseMessage):
    msg_class: str = "conflict_warning"
    priority: int = Priority.EMERGENCY
    ack_required: bool = False
    ttl: float = 5.0

    conflict_type: str          # altitude | sector | proximity | launch_queue
    conflicting_drone_id: Optional[str] = None
    recommended_action: str     # hold | ascend | descend | vacate_sector
    severity: str               # warning | critical


# ---------------------------------------------------------------------------
# Safety Override  (SafetyEngine / operator → drone)
# These are highest-priority commands; must be idempotent.
# ---------------------------------------------------------------------------

class SafetyOverrideMessage(BaseMessage):
    msg_class: str = "safety_override"
    priority: int = Priority.EMERGENCY
    ack_required: bool = True
    ttl: float = 10.0

    action: str             # emergency_hold | rtl | land | disarm
    reason: str
    issued_by: str          # operator | safety_engine | collision_manager


# ---------------------------------------------------------------------------
# Event Log  (any service → broker; diagnostics only)
# ---------------------------------------------------------------------------

class EventLogMessage(BaseMessage):
    msg_class: str = "event_log"
    priority: int = Priority.DIAGNOSTICS
    ack_required: bool = False
    ttl: float = 60.0

    event_type: str
    description: str
    data: Dict[str, Any] = {}


# ---------------------------------------------------------------------------
# Topology Update  (FleetManager → UI; mesh visibility)
# ---------------------------------------------------------------------------

class TopologyUpdateMessage(BaseMessage):
    msg_class: str = "topology_update"
    priority: int = Priority.DIAGNOSTICS
    ack_required: bool = False
    ttl: float = 30.0

    nodes: List[str]                          # all known node IDs
    relay_paths: Dict[str, List[str]] = {}    # target_id → [relay1, ...]
    degraded_links: List[str] = []            # node IDs with poor links
    last_seen: Dict[str, float] = {}          # node_id → UTC timestamp
    packet_loss: Dict[str, float] = {}        # node_id → loss pct (0–100)


# ---------------------------------------------------------------------------
# Phase 2 – Intent Broadcast  (drone → all peers via GCS relay, 0.2 Hz)
# Compact: tells peers what the drone plans to do in the next time window.
# Followers use this to compute their own offset waypoints.
# Relay uses this to reposition for mesh continuity.
# ---------------------------------------------------------------------------

class IntentBroadcastMessage(BaseMessage):
    msg_class: str = "intent_broadcast"
    priority: int = Priority.CONTROL
    ack_required: bool = False
    ttl: float = 15.0

    current_sector: str
    next_sector: Optional[str] = None        # where this drone is heading next
    altitude_band: str
    planned_heading: float                   # degrees
    planned_speed_ms: float
    time_window_s: float = 30.0              # intent validity window


# ---------------------------------------------------------------------------
# Phase 2 – Path / Corridor Reservation  (drone → CollisionManager)
# Drone announces the air corridor it intends to occupy.
# CollisionManager checks against existing reservations and either grants
# the reservation or issues a RerouteSuggestion.
# ---------------------------------------------------------------------------

class PathReservationMessage(BaseMessage):
    msg_class: str = "path_reservation"
    priority: int = Priority.MISSION
    ack_required: bool = False
    ttl: float = 60.0

    corridor_id: str                         # unique per drone per leg
    center_lat: float
    center_lon: float
    radius_m: float = 30.0                   # horizontal exclusion radius
    altitude_band: str
    duration_s: float = 30.0                 # how long the corridor is needed
    action: str = "reserve"                  # reserve | release


# ---------------------------------------------------------------------------
# Phase 2 – Reroute Suggestion  (CollisionManager → UI + drone)
# Advisory only – operator confirms before it is executed.
# ---------------------------------------------------------------------------

class RerouteSuggestionMessage(BaseMessage):
    msg_class: str = "reroute_suggestion"
    priority: int = Priority.CONTROL
    ack_required: bool = False
    ttl: float = 30.0

    for_drone_id: str
    conflict_type: str                        # corridor | sector | altitude
    reason: str
    suggested_action: str                     # change_sector | change_altitude | hold_and_wait
    suggested_sector: Optional[str] = None
    suggested_altitude_band: Optional[str] = None
    auto_accept_after_s: Optional[float] = None  # None = operator must confirm


# ---------------------------------------------------------------------------
# Phase 2 – Formation Command  (FormationManager → drones via GCS)
# Sets formation type and assigns each drone its role + offset.
# ---------------------------------------------------------------------------

class FormationOffsetEntry(BaseModel):
    drone_id: str
    lat_offset_m: float = 0.0               # metres north (+) / south (-)
    lon_offset_m: float = 0.0               # metres east (+) / west (-)
    alt_offset_m: float = 0.0               # relative to leader altitude


class FormationCommandMessage(BaseMessage):
    msg_class: str = "formation_command"
    priority: int = Priority.CONTROL
    ack_required: bool = True
    ttl: float = 30.0

    formation_type: str                      # spread | leader_follow | relay_chain
    leader_id: str
    relay_id: Optional[str] = None
    offsets: List[FormationOffsetEntry] = [] # one per follower


# ---------------------------------------------------------------------------
# Phase 2 – Sector Reassignment  (PatrolManager → drone + UI)
# Reassigns a patrol zone from one drone to another.
# Operator must confirm (or simulator auto-confirms for demo).
# ---------------------------------------------------------------------------

class SectorReassignmentMessage(BaseMessage):
    msg_class: str = "sector_reassignment"
    priority: int = Priority.MISSION
    ack_required: bool = True
    ttl: float = 60.0

    zone_id: str
    from_drone_id: Optional[str] = None     # None if zone was unoccupied
    to_drone_id: str
    reason: str                              # drone_lost | operator | load_balance


# ---------------------------------------------------------------------------
# Factory – deserialize any message dict back to its typed class
# ---------------------------------------------------------------------------

_CLASS_MAP = {
    "heartbeat": HeartbeatMessage,
    "telemetry_summary": TelemetrySummaryMessage,
    "mission_command": MissionCommandMessage,
    "mission_ack": MissionAckMessage,
    "role_change": RoleChangeMessage,
    "conflict_warning": ConflictWarningMessage,
    "safety_override": SafetyOverrideMessage,
    "event_log": EventLogMessage,
    "topology_update": TopologyUpdateMessage,
    # Phase 2
    "intent_broadcast": IntentBroadcastMessage,
    "path_reservation": PathReservationMessage,
    "reroute_suggestion": RerouteSuggestionMessage,
    "formation_command": FormationCommandMessage,
    "sector_reassignment": SectorReassignmentMessage,
}


def message_from_dict(data: Dict[str, Any]) -> BaseMessage:
    cls = _CLASS_MAP.get(data.get("msg_class", ""), BaseMessage)
    return cls.model_validate(data)
