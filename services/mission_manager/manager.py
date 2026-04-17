"""
FxUAV Mission Manager (Phase 1)

Stores missions, transforms them into compact command packets, and
tracks acceptance / completion state per drone.

Mission lifecycle:
  PENDING → ACCEPTED → ACTIVE → PAUSED → COMPLETED
                                        → FAILED
                                        → ABORTED

All mission commands are sent through the broker (→ transport_out),
not directly to the transport adapter.
"""

import asyncio
import logging
import time
import uuid
from dataclasses import dataclass, field
from enum import auto
from typing import Any, Dict, List, Optional

from protocol.messages import (
    MissionCommandMessage,
    MissionAckMessage,
    EventLogMessage,
    Waypoint,
    Priority,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Mission state machine
# ---------------------------------------------------------------------------

class MissionStatus:
    PENDING = "pending"
    ACCEPTED = "accepted"
    ACTIVE = "active"
    PAUSED = "paused"
    COMPLETED = "completed"
    FAILED = "failed"
    ABORTED = "aborted"


@dataclass
class Mission:
    mission_id: str
    drone_id: str
    waypoints: List[Waypoint]
    status: str = MissionStatus.PENDING
    created_at: float = field(default_factory=time.monotonic)
    started_at: Optional[float] = None
    completed_at: Optional[float] = None
    current_leg: int = 0
    version: int = 1

    def to_dict(self) -> Dict[str, Any]:
        return {
            "mission_id": self.mission_id,
            "drone_id": self.drone_id,
            "status": self.status,
            "current_leg": self.current_leg,
            "total_legs": len(self.waypoints),
            "version": self.version,
        }


# ---------------------------------------------------------------------------
# Pending command tracking (for ack matching)
# ---------------------------------------------------------------------------

@dataclass
class PendingCommand:
    msg_id: str
    mission_id: Optional[str]
    drone_id: str
    command: str
    sent_at: float = field(default_factory=time.monotonic)
    resolved: bool = False


# ---------------------------------------------------------------------------
# Mission Manager
# ---------------------------------------------------------------------------

class MissionManager:
    """
    Manages mission lifecycle.
    Communicates only through the broker; holds no transport reference.
    """

    def __init__(self, broker, config: Dict[str, Any]):
        self._broker = broker
        self._missions: Dict[str, Mission] = {}           # mission_id → Mission
        self._drone_mission: Dict[str, str] = {}          # drone_id → mission_id
        self._pending_cmds: Dict[str, PendingCommand] = {}

        broker.subscribe("mission_ack", self._on_mission_ack)

    # ------------------------------------------------------------------
    # Mission creation & upload
    # ------------------------------------------------------------------

    def create_mission(
        self, drone_id: str, waypoints: List[Dict[str, Any]]
    ) -> Mission:
        mission_id = str(uuid.uuid4())[:8].upper()
        wps = [Waypoint(**wp) if isinstance(wp, dict) else wp for wp in waypoints]
        mission = Mission(
            mission_id=mission_id,
            drone_id=drone_id,
            waypoints=wps,
        )
        self._missions[mission_id] = mission
        logger.info("Mission %s created for %s (%d waypoints)",
                    mission_id, drone_id, len(wps))
        return mission

    async def upload_mission(self, mission: Mission) -> str:
        """Upload a mission to a drone; returns the command msg_id."""
        msg = MissionCommandMessage(
            source_id="GCS-001",
            target_id=mission.drone_id,
            command="upload_mission",
            mission_id=mission.mission_id,
            waypoints=mission.waypoints,
            priority=Priority.MISSION,
            ack_required=True,
        )
        await self._send_command(msg, mission.mission_id)
        self._drone_mission[mission.drone_id] = mission.mission_id
        return msg.msg_id

    # ------------------------------------------------------------------
    # Command shortcuts
    # ------------------------------------------------------------------

    async def send_command(
        self,
        drone_id: str,
        command: str,
        params: Optional[Dict[str, Any]] = None,
        priority: int = Priority.MISSION,
        ack_required: bool = True,
        mission_id: Optional[str] = None,
    ) -> str:
        """Send a mission-level command to a specific drone."""
        msg = MissionCommandMessage(
            source_id="GCS-001",
            target_id=drone_id,
            command=command,
            params=params or {},
            mission_id=mission_id,
            priority=priority,
            ack_required=ack_required,
        )
        await self._send_command(msg, mission_id)
        return msg.msg_id

    async def send_broadcast_command(
        self,
        command: str,
        params: Optional[Dict[str, Any]] = None,
        priority: int = Priority.EMERGENCY,
    ) -> str:
        """Broadcast a command to all drones (emergency use)."""
        msg = MissionCommandMessage(
            source_id="GCS-001",
            target_id=None,
            broadcast=True,
            command=command,
            params=params or {},
            priority=priority,
            ack_required=False,   # broadcast acks would flood the channel
        )
        await self._broker.publish("transport_out", msg)
        logger.warning("Mission: BROADCAST command '%s'", command)
        return msg.msg_id

    # ------------------------------------------------------------------
    # Convenience fleet-wide actions
    # ------------------------------------------------------------------

    async def hold_all(self) -> None:
        await self.send_broadcast_command("hold", priority=Priority.EMERGENCY)

    async def rtl_all(self) -> None:
        await self.send_broadcast_command("rtl", priority=Priority.EMERGENCY)

    async def land_all(self) -> None:
        await self.send_broadcast_command("land", priority=Priority.EMERGENCY)

    # ------------------------------------------------------------------
    # Mission state transitions
    # ------------------------------------------------------------------

    def mark_active(self, mission_id: str) -> None:
        m = self._missions.get(mission_id)
        if m and m.status == MissionStatus.ACCEPTED:
            m.status = MissionStatus.ACTIVE
            m.started_at = time.monotonic()

    def advance_leg(self, drone_id: str) -> None:
        mid = self._drone_mission.get(drone_id)
        if mid:
            m = self._missions[mid]
            m.current_leg = min(m.current_leg + 1, len(m.waypoints) - 1)

    def complete_mission(self, drone_id: str) -> None:
        mid = self._drone_mission.pop(drone_id, None)
        if mid:
            m = self._missions.get(mid)
            if m:
                m.status = MissionStatus.COMPLETED
                m.completed_at = time.monotonic()
                logger.info("Mission %s COMPLETED for %s", mid, drone_id)

    def abort_mission(self, drone_id: str) -> None:
        mid = self._drone_mission.pop(drone_id, None)
        if mid:
            m = self._missions.get(mid)
            if m and m.status not in (MissionStatus.COMPLETED,):
                m.status = MissionStatus.ABORTED
                logger.info("Mission %s ABORTED for %s", mid, drone_id)

    def get_mission(self, mission_id: str) -> Optional[Mission]:
        return self._missions.get(mission_id)

    def get_drone_mission(self, drone_id: str) -> Optional[Mission]:
        mid = self._drone_mission.get(drone_id)
        return self._missions.get(mid) if mid else None

    def get_all_missions(self) -> Dict[str, Dict]:
        return {mid: m.to_dict() for mid, m in self._missions.items()}

    # ------------------------------------------------------------------
    # ACK handler
    # ------------------------------------------------------------------

    async def _on_mission_ack(self, topic: str, msg: MissionAckMessage) -> None:
        pending = self._pending_cmds.get(msg.ack_for_msg_id)
        if pending is None:
            return

        pending.resolved = True
        logger.info("Mission: ACK from %s cmd=%s accepted=%s",
                    msg.source_id, pending.command, msg.accepted)

        if msg.accepted and pending.mission_id:
            m = self._missions.get(pending.mission_id)
            if m and m.status == MissionStatus.PENDING:
                m.status = MissionStatus.ACCEPTED
                logger.info("Mission %s ACCEPTED by %s",
                            pending.mission_id, msg.source_id)
                await self._broker.publish("event_log", {
                    "event_type": "mission_assigned",
                    "drone_id": msg.source_id,
                    "mission_id": pending.mission_id,
                })
                await self._broker.publish("ui_push", {
                    "type": "mission_update",
                    "missions": self.get_all_missions(),
                })
        elif not msg.accepted:
            logger.warning("Mission ACK REJECTED by %s: %s",
                           msg.source_id, msg.reason)

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    async def _send_command(
        self, msg: MissionCommandMessage, mission_id: Optional[str]
    ) -> None:
        self._pending_cmds[msg.msg_id] = PendingCommand(
            msg_id=msg.msg_id,
            mission_id=mission_id,
            drone_id=msg.target_id or "broadcast",
            command=msg.command,
        )
        await self._broker.publish("transport_out", msg)
        logger.info("Mission: → %s cmd=%s mission=%s",
                    msg.target_id, msg.command, mission_id)
