"""
FxUAV Vehicle Agent (Phase 1 + Phase 2)

Phase 1:
  - State machine: IDLE → ARMED → TAKING_OFF → MISSION → HOLD → RETURNING → LANDING → LANDED
  - Heartbeat (1 Hz), telemetry summary (0.5 Hz)
  - Command processing, battery simulation, local safety hold/RTL

Phase 2 additions:
  - Intent broadcast (0.2 Hz) when LEADER: announces planned heading/sector
  - Formation offset navigation: when FOLLOWER, navigates to leader-offset waypoint
  - Relay positioning: when RELAY, navigates to computed relay position
  - goto_waypoint command handling for formation/relay moves
"""

import asyncio
import logging
import math
import random
import time
import uuid
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    HeartbeatMessage,
    TelemetrySummaryMessage,
    MissionAckMessage,
    MissionCommandMessage,
    SafetyOverrideMessage,
    ConflictWarningMessage,
    RoleChangeMessage,
    IntentBroadcastMessage,
    FormationCommandMessage,
    DroneMode,
    DroneRole,
    AltitudeBand,
    Priority,
    Waypoint,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

HEARTBEAT_INTERVAL_S = 1.0
TELEMETRY_INTERVAL_S = 2.0
INTENT_BROADCAST_INTERVAL_S = 5.0  # Phase 2: leader broadcasts intent
LOCAL_HOLD_TIMEOUT_S = 10.0     # no GCS message → enter local HOLD
LOCAL_RTL_TIMEOUT_S = 30.0     # no GCS message + in hold → RTL

BATTERY_DRAIN_PER_S = 0.005    # % per second when airborne

TAKEOFF_CLIMB_RATE_MS = 2.0    # m/s
LANDING_SINK_RATE_MS = 1.5     # m/s
PATROL_SPEED_MS = 5.0          # m/s horizontal cruise

EARTH_RADIUS_M = 6_371_000.0


def _bearing_and_distance(
    lat1: float, lon1: float, lat2: float, lon2: float
) -> Tuple[float, float]:
    d_lat = math.radians(lat2 - lat1)
    d_lon = math.radians(lon2 - lon1)
    a = (math.sin(d_lat / 2) ** 2
         + math.cos(math.radians(lat1))
         * math.cos(math.radians(lat2))
         * math.sin(d_lon / 2) ** 2)
    dist_m = EARTH_RADIUS_M * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    brg = math.degrees(math.atan2(
        math.sin(math.radians(lon2 - lon1)) * math.cos(math.radians(lat2)),
        math.cos(math.radians(lat1)) * math.sin(math.radians(lat2))
        - math.sin(math.radians(lat1)) * math.cos(math.radians(lat2))
        * math.cos(math.radians(lon2 - lon1)),
    )) % 360
    return brg, dist_m


def _move_position(
    lat: float, lon: float, bearing_deg: float, dist_m: float
) -> Tuple[float, float]:
    """Move a GPS point by dist_m along bearing_deg."""
    R = EARTH_RADIUS_M
    brg = math.radians(bearing_deg)
    lat1 = math.radians(lat)
    lon1 = math.radians(lon)
    lat2 = math.asin(
        math.sin(lat1) * math.cos(dist_m / R)
        + math.cos(lat1) * math.sin(dist_m / R) * math.cos(brg)
    )
    lon2 = lon1 + math.atan2(
        math.sin(brg) * math.sin(dist_m / R) * math.cos(lat1),
        math.cos(dist_m / R) - math.sin(lat1) * math.sin(lat2),
    )
    return math.degrees(lat2), math.degrees(lon2)


# ---------------------------------------------------------------------------
# Vehicle Agent
# ---------------------------------------------------------------------------

class VehicleAgent:
    """Simulated drone vehicle with local safety and state machine."""

    def __init__(
        self,
        drone_id: str,
        transport,
        start_lat: float,
        start_lon: float,
        altitude_band: str = AltitudeBand.LOW,
        sector: str = "A",
        role: str = DroneRole.FOLLOWER,
        patrol_waypoints: Optional[List[Dict]] = None,
    ):
        self.drone_id = drone_id
        self._transport = transport

        # Physical state
        self._lat = start_lat
        self._lon = start_lon
        self._home_lat = start_lat
        self._home_lon = start_lon
        self._altitude_m = 0.0
        self._heading_deg = 0.0
        self._ground_speed_ms = 0.0
        self._battery_pct = 100.0

        # Operational state
        self._mode = DroneMode.IDLE
        self._role = role
        self._altitude_band = altitude_band
        self._sector = sector
        self._target_altitude_m = self._band_target_altitude(altitude_band)
        self._intent_state = "nominal"

        # Mission state
        self._waypoints: List[Waypoint] = []
        self._current_leg = 0
        self._mission_id: Optional[str] = None
        self._patrol_waypoints: List[Dict] = patrol_waypoints or []
        self._patrol_leg = 0

        # Safety / comms
        self._last_gcs_msg_time = time.monotonic()
        self._processed_msg_ids: set = set()   # idempotency
        self._local_hold_active = False
        self._seq = 0

        # Phase 2 – formation state
        self._formation_type: Optional[str] = None
        self._formation_leader_id: Optional[str] = None
        self._formation_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._goto_target: Optional[Tuple[float, float, float]] = None   # (lat, lon, alt)

        # Loop timing
        self._last_heartbeat_time = 0.0
        self._last_telemetry_time = 0.0
        self._last_intent_time = 0.0
        self._sim_step_time = 0.0

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    async def run(self) -> None:
        logger.info("VehicleAgent %s starting", self.drone_id)
        await asyncio.gather(
            self._heartbeat_loop(),
            self._telemetry_loop(),
            self._intent_broadcast_loop(),   # Phase 2
            self._command_loop(),
            self._simulation_loop(),
        )

    # ------------------------------------------------------------------
    # Heartbeat loop
    # ------------------------------------------------------------------

    async def _heartbeat_loop(self) -> None:
        while True:
            try:
                await asyncio.sleep(HEARTBEAT_INTERVAL_S)
                msg = HeartbeatMessage(
                    source_id=self.drone_id,
                    target_id="GCS-001",
                    mode=self._mode,
                    role=self._role,
                    battery_pct=round(self._battery_pct, 1),
                    altitude_m=round(self._altitude_m, 1),
                    lat=self._lat,
                    lon=self._lon,
                    rssi=random.randint(-85, -55),
                    link_quality=round(random.uniform(0.85, 1.0), 2),
                    sequence=self._next_seq(),
                )
                await self._transport.agent_send(msg, self.drone_id)
            except asyncio.CancelledError:
                break

    # ------------------------------------------------------------------
    # Telemetry summary loop  (rate-limited, compact)
    # ------------------------------------------------------------------

    async def _telemetry_loop(self) -> None:
        while True:
            try:
                await asyncio.sleep(TELEMETRY_INTERVAL_S)
                msg = TelemetrySummaryMessage(
                    source_id=self.drone_id,
                    target_id="GCS-001",
                    mode=self._mode,
                    role=self._role,
                    battery_pct=round(self._battery_pct, 1),
                    altitude_m=round(self._altitude_m, 1),
                    lat=self._lat,
                    lon=self._lon,
                    heading_deg=round(self._heading_deg, 1),
                    ground_speed_ms=round(self._ground_speed_ms, 2),
                    altitude_band=self._altitude_band,
                    intent_state=self._intent_state,
                    protected_sector=self._sector,
                    immediate_hazard=False,
                    mission_leg=self._current_leg,
                    rssi=random.randint(-85, -55),
                    link_quality=round(random.uniform(0.85, 1.0), 2),
                    sequence=self._next_seq(),
                )
                await self._transport.agent_send(msg, self.drone_id)
            except asyncio.CancelledError:
                break

    # ------------------------------------------------------------------
    # Phase 2 – Intent broadcast loop  (leader only, 0.2 Hz)
    # ------------------------------------------------------------------

    async def _intent_broadcast_loop(self) -> None:
        while True:
            try:
                await asyncio.sleep(INTENT_BROADCAST_INTERVAL_S)
                if self._role != DroneRole.LEADER:
                    continue
                if self._mode not in ("mission", "hold", "taking_off"):
                    continue
                msg = IntentBroadcastMessage(
                    source_id=self.drone_id,
                    target_id="GCS-001",
                    current_sector=self._sector,
                    altitude_band=self._altitude_band,
                    planned_heading=round(self._heading_deg, 1),
                    planned_speed_ms=round(self._ground_speed_ms, 2),
                    time_window_s=INTENT_BROADCAST_INTERVAL_S * 2,
                    sequence=self._next_seq(),
                )
                await self._transport.agent_send(msg, self.drone_id)
            except asyncio.CancelledError:
                break

    # ------------------------------------------------------------------
    # Command receive loop
    # ------------------------------------------------------------------

    async def _command_loop(self) -> None:
        while True:
            try:
                msg = await self._transport.agent_receive(self.drone_id, timeout=0.5)
                if msg is None:
                    await self._check_local_safety()
                    continue

                self._last_gcs_msg_time = time.monotonic()
                self._local_hold_active = False

                # Idempotency: skip already-processed messages
                if msg.msg_id in self._processed_msg_ids:
                    logger.debug("%s: duplicate msg %s ignored", self.drone_id, msg.msg_id[:8])
                    continue
                self._processed_msg_ids.add(msg.msg_id)
                # Keep set bounded
                if len(self._processed_msg_ids) > 500:
                    self._processed_msg_ids.pop()

                await self._dispatch_command(msg)

            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.error("%s command loop error: %s", self.drone_id, exc, exc_info=True)

    async def _dispatch_command(self, msg) -> None:
        if isinstance(msg, (SafetyOverrideMessage,)):
            await self._handle_safety_override(msg)
        elif isinstance(msg, MissionCommandMessage):
            await self._handle_mission_command(msg)
        elif isinstance(msg, RoleChangeMessage):
            self._role = msg.new_role
            logger.info("%s role → %s", self.drone_id, self._role)
            await self._send_ack(msg.msg_id, True, "role updated")
        elif isinstance(msg, FormationCommandMessage):
            await self._handle_formation_command(msg)
        elif isinstance(msg, ConflictWarningMessage):
            logger.warning("%s CONFLICT WARNING: %s", self.drone_id, msg.conflict_type)
            # Layer A: enter hold if not already holding
            if self._mode not in (DroneMode.HOLD, DroneMode.RETURNING, DroneMode.LANDING):
                self._transition(DroneMode.HOLD, "local conflict response")

    async def _handle_safety_override(self, msg: SafetyOverrideMessage) -> None:
        action = msg.action
        logger.warning("%s SAFETY OVERRIDE: %s (%s)", self.drone_id, action, msg.reason)
        if action == "emergency_hold":
            self._transition(DroneMode.HOLD, msg.reason)
            self._intent_state = "holding"
        elif action == "rtl":
            self._transition(DroneMode.RETURNING, msg.reason)
            self._intent_state = "returning"
        elif action == "land":
            self._transition(DroneMode.LANDING, msg.reason)
            self._intent_state = "landing"
        elif action == "disarm":
            self._transition(DroneMode.IDLE, msg.reason)

    async def _handle_mission_command(self, msg: MissionCommandMessage) -> None:
        cmd = msg.command
        logger.info("%s cmd: %s", self.drone_id, cmd)

        if cmd == "arm":
            if self._mode == DroneMode.IDLE:
                self._transition(DroneMode.ARMED, "arm command")
                await self._send_ack(msg.msg_id, True)
            else:
                await self._send_ack(msg.msg_id, False, f"cannot arm in mode {self._mode}")

        elif cmd == "takeoff":
            if self._mode in (DroneMode.ARMED, DroneMode.IDLE):
                self._transition(DroneMode.TAKING_OFF, "takeoff command")
                self._intent_state = "ascending"
                await self._send_ack(msg.msg_id, True)
            else:
                await self._send_ack(msg.msg_id, False, f"mode {self._mode}")

        elif cmd == "hold":
            self._transition(DroneMode.HOLD, "GCS hold command")
            self._intent_state = "holding"
            await self._send_ack(msg.msg_id, True)

        elif cmd == "resume":
            if self._mode == DroneMode.HOLD:
                self._transition(DroneMode.MISSION, "resumed")
                self._intent_state = "nominal"
                await self._send_ack(msg.msg_id, True)
            else:
                await self._send_ack(msg.msg_id, False, f"not in hold (mode={self._mode})")

        elif cmd == "rtl":
            self._transition(DroneMode.RETURNING, "RTL command")
            self._intent_state = "returning"
            await self._send_ack(msg.msg_id, True)

        elif cmd == "land":
            self._transition(DroneMode.LANDING, "land command")
            self._intent_state = "landing"
            await self._send_ack(msg.msg_id, True)

        elif cmd == "abort":
            self._mission_id = None
            self._transition(DroneMode.HOLD, "mission aborted")
            await self._send_ack(msg.msg_id, True)

        elif cmd == "pause":
            if self._mode == DroneMode.MISSION:
                self._transition(DroneMode.HOLD, "mission paused")
                await self._send_ack(msg.msg_id, True)
            else:
                await self._send_ack(msg.msg_id, False, "not in mission")

        elif cmd == "upload_mission":
            self._waypoints = msg.waypoints or []
            self._current_leg = 0
            self._mission_id = msg.mission_id
            logger.info("%s mission %s uploaded (%d WPs)",
                        self.drone_id, msg.mission_id, len(self._waypoints))
            await self._send_ack(msg.msg_id, True)

        elif cmd == "goto_waypoint":
            # Phase 2: formation/relay position command
            p = msg.params
            if p.get("lat") and p.get("lon"):
                self._goto_target = (
                    p["lat"], p["lon"],
                    p.get("alt_m", self._target_altitude_m)
                )
            await self._send_ack(msg.msg_id, True)

        else:
            await self._send_ack(msg.msg_id, False, f"unknown command {cmd}")

    async def _handle_formation_command(self, msg: FormationCommandMessage) -> None:
        """Update this drone's formation role and offset."""
        self._formation_type = msg.formation_type
        self._formation_leader_id = msg.leader_id

        if msg.leader_id == self.drone_id:
            self._role = DroneRole.LEADER
        elif msg.relay_id == self.drone_id:
            self._role = DroneRole.RELAY
        else:
            self._role = DroneRole.FOLLOWER
            # Find offset for this drone
            for entry in msg.offsets:
                if entry.drone_id == self.drone_id:
                    self._formation_offset = (
                        entry.lat_offset_m,
                        entry.lon_offset_m,
                        entry.alt_offset_m,
                    )
                    break

        await self._send_ack(msg.msg_id, True, f"formation={msg.formation_type} role={self._role}")
        logger.info("%s formation set: type=%s role=%s", self.drone_id, msg.formation_type, self._role)

    # ------------------------------------------------------------------
    # Simulation physics loop
    # ------------------------------------------------------------------

    async def _simulation_loop(self) -> None:
        dt = 0.2   # seconds per physics step
        while True:
            try:
                await asyncio.sleep(dt)
                self._step_physics(dt)
            except asyncio.CancelledError:
                break

    def _step_physics(self, dt: float) -> None:
        mode = self._mode

        if mode == DroneMode.TAKING_OFF:
            self._altitude_m += TAKEOFF_CLIMB_RATE_MS * dt
            self._ground_speed_ms = 0.0
            if self._altitude_m >= self._target_altitude_m:
                self._altitude_m = self._target_altitude_m
                self._transition(DroneMode.MISSION, "altitude reached")
                self._intent_state = "nominal"
            self._battery_pct -= BATTERY_DRAIN_PER_S * dt

        elif mode == DroneMode.MISSION:
            # Phase 2: if a goto_target is active (formation/relay), navigate to it first
            if self._goto_target is not None:
                t_lat, t_lon, t_alt = self._goto_target
                self._navigate_to(t_lat, t_lon, dt)
                _, dist = _bearing_and_distance(self._lat, self._lon, t_lat, t_lon)
                if dist < 3.0:
                    self._goto_target = None   # arrived
            else:
                self._step_patrol(dt)
            self._battery_pct -= BATTERY_DRAIN_PER_S * dt

        elif mode == DroneMode.HOLD:
            self._ground_speed_ms = 0.0
            self._battery_pct -= BATTERY_DRAIN_PER_S * 0.6 * dt

        elif mode == DroneMode.RETURNING:
            self._navigate_to(self._home_lat, self._home_lon, dt)
            brg, dist = _bearing_and_distance(
                self._lat, self._lon, self._home_lat, self._home_lon
            )
            if dist < 2.0:
                self._transition(DroneMode.LANDING, "home reached")
                self._intent_state = "landing"
            self._battery_pct -= BATTERY_DRAIN_PER_S * dt

        elif mode == DroneMode.LANDING:
            self._altitude_m = max(0.0, self._altitude_m - LANDING_SINK_RATE_MS * dt)
            self._ground_speed_ms = max(0.0, self._ground_speed_ms - 0.5 * dt)
            if self._altitude_m <= 0.1:
                self._altitude_m = 0.0
                self._ground_speed_ms = 0.0
                self._transition(DroneMode.LANDED, "landed")
                self._intent_state = "nominal"
            self._battery_pct -= BATTERY_DRAIN_PER_S * 0.4 * dt

        self._battery_pct = max(0.0, self._battery_pct)

    def _step_patrol(self, dt: float) -> None:
        """Navigate along the patrol polygon."""
        if not self._patrol_waypoints:
            return

        target = self._patrol_waypoints[self._patrol_leg % len(self._patrol_waypoints)]
        t_lat, t_lon = target["lat"], target["lon"]
        self._navigate_to(t_lat, t_lon, dt)

        brg, dist = _bearing_and_distance(self._lat, self._lon, t_lat, t_lon)
        if dist < 3.0:
            self._patrol_leg += 1
            self._current_leg = self._patrol_leg % len(self._patrol_waypoints)

    def _navigate_to(self, t_lat: float, t_lon: float, dt: float) -> None:
        """Move toward a lat/lon at patrol speed."""
        brg, dist = _bearing_and_distance(self._lat, self._lon, t_lat, t_lon)
        step_m = min(PATROL_SPEED_MS * dt, dist)
        self._lat, self._lon = _move_position(self._lat, self._lon, brg, step_m)
        self._heading_deg = brg
        self._ground_speed_ms = PATROL_SPEED_MS if dist > 0.5 else 0.0

    # ------------------------------------------------------------------
    # Local safety (Layer A)
    # ------------------------------------------------------------------

    async def _check_local_safety(self) -> None:
        if self._mode in (DroneMode.IDLE, DroneMode.LANDED):
            return
        age = time.monotonic() - self._last_gcs_msg_time
        if age > LOCAL_RTL_TIMEOUT_S and not self._local_hold_active:
            logger.warning("%s LOCAL SAFETY: no GCS for %.0fs → RTL", self.drone_id, age)
            self._transition(DroneMode.RETURNING, "local safety RTL")
            self._intent_state = "returning"
        elif age > LOCAL_HOLD_TIMEOUT_S and not self._local_hold_active:
            logger.warning("%s LOCAL SAFETY: no GCS for %.0fs → HOLD", self.drone_id, age)
            self._local_hold_active = True
            if self._mode == DroneMode.MISSION:
                self._transition(DroneMode.HOLD, "local safety hold")

    # ------------------------------------------------------------------
    # State machine helpers
    # ------------------------------------------------------------------

    def _transition(self, new_mode: str, reason: str = "") -> None:
        if self._mode != new_mode:
            logger.info("%s mode %s → %s [%s]",
                        self.drone_id, self._mode, new_mode, reason)
            self._mode = new_mode

    def _band_target_altitude(self, band: str) -> float:
        defaults = {
            AltitudeBand.LOW: 40.0,
            AltitudeBand.MID: 70.0,
            AltitudeBand.HIGH: 100.0,
        }
        return defaults.get(band, 40.0)

    # ------------------------------------------------------------------
    # Ack helper
    # ------------------------------------------------------------------

    async def _send_ack(
        self,
        ack_for_msg_id: str,
        accepted: bool,
        reason: Optional[str] = None,
    ) -> None:
        ack = MissionAckMessage(
            source_id=self.drone_id,
            target_id="GCS-001",
            ack_for_msg_id=ack_for_msg_id,
            accepted=accepted,
            reason=reason,
            sequence=self._next_seq(),
        )
        await self._transport.agent_send(ack, self.drone_id)

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    # ------------------------------------------------------------------
    # Read-only properties for status
    # ------------------------------------------------------------------

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def position(self) -> Tuple[float, float]:
        return self._lat, self._lon

    @property
    def altitude(self) -> float:
        return self._altitude_m

    @property
    def battery(self) -> float:
        return self._battery_pct
