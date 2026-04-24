"""
FxUAV MAVLink Bridge – Real Drone Companion Computer Agent

Runs on each drone's companion computer (Raspberry Pi, Jetson, etc.).
Bridges between:
  - The Microhard P900 radio  (FxUAV framed JSON messages over serial)
  - The flight controller     (MAVLink over serial, ArduCopter / PX4)

What it does:
  1. Reads MAVLink telemetry from FC → packages as HeartbeatMessage /
     TelemetrySummaryMessage → frames → sends over P900 to GCS.
  2. Reads FxUAV commands arriving on P900 from GCS → translates to
     MAVLink commands → sends to FC.
  3. Sends MissionAckMessage back to GCS for every ack_required command.
  4. Enforces Layer-A local safety: if no GCS message for 10 s → LOITER;
     if no GCS message for 30 s → RTL.

Usage (on companion computer):
    pip install pymavlink pyserial-asyncio pydantic pyyaml
    python mavlink_agent.py --config mavlink_config.yaml

Config file: vehicle_agent/mavlink_config.yaml
"""

import argparse
import asyncio
import json
import logging
import math
import os
import sys
import time
from typing import Optional, Set

import yaml

# ── Make protocol + framing importable from the repo root ──────────────────
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from protocol.messages import (
    HeartbeatMessage,
    MissionAckMessage,
    TelemetrySummaryMessage,
    message_from_dict,
)
from services.transport_adapter.framing import FrameDecoder, encode

logger = logging.getLogger("mavlink_agent")

# ArduCopter custom_mode numbers
_ARDU_MODE = {
    0:  "hold",       # STABILIZE
    1:  "hold",       # ACRO
    2:  "hold",       # ALT_HOLD
    3:  "mission",    # AUTO
    4:  "hold",       # GUIDED (position commanded externally)
    5:  "hold",       # LOITER
    6:  "returning",  # RTL
    7:  "hold",       # CIRCLE
    9:  "landing",    # LAND
    11: "hold",       # DRIFT
    13: "hold",       # SPORT
    16: "hold",       # POSHOLD
    17: "hold",       # BRAKE
    20: "mission",    # AUTO (AVOID_ADSB)
    21: "hold",       # GUIDED_NOGPS
}

# MAVLink armed flag
_MAV_MODE_FLAG_SAFETY_ARMED = 128


class MAVLinkAgent:
    """
    Companion computer agent that bridges the GCS (via P900) and the
    flight controller (via MAVLink serial).

    All blocking MAVLink I/O runs in a thread-pool executor so the asyncio
    event loop is never blocked.
    """

    LOCAL_HOLD_TIMEOUT_S = 10.0    # no GCS msg → LOITER
    LOCAL_RTL_TIMEOUT_S  = 30.0    # no GCS msg → RTL
    HEARTBEAT_INTERVAL_S = 1.0
    TELEMETRY_INTERVAL_S = 2.0

    def __init__(self, config: dict):
        self._drone_id: str   = config["drone_id"]
        self._gcs_id: str     = config.get("gcs_id", "GCS-001")
        self._fc_port: str    = config["fc_serial_port"]
        self._fc_baud: int    = config.get("fc_baud_rate", 57600)
        self._p900_port: str  = config["p900_serial_port"]
        self._p900_baud: int  = config.get("p900_baud_rate", 115200)

        # Telemetry state (updated from MAVLink)
        self._lat: float          = 0.0
        self._lon: float          = 0.0
        self._alt_m: float        = 0.0
        self._heading_deg: float  = 0.0
        self._ground_speed: float = 0.0
        self._battery_pct: float  = 100.0
        self._armed: bool         = False
        self._mode: str           = "idle"
        self._role: str           = "unassigned"
        self._rssi: int           = -70

        # Idempotency
        self._processed_msg_ids: Set[str] = set()
        self._seq: int = 0

        # Local safety timer
        self._last_gcs_msg_time: float = time.monotonic()
        self._local_hold_active: bool  = False
        self._local_rtl_active: bool   = False

        # MAVLink connection (set in run())
        self._fc = None
        # P900 serial writer (set in run())
        self._p900_writer = None
        self._decoder = FrameDecoder()

    # ------------------------------------------------------------------
    # Entry point
    # ------------------------------------------------------------------

    async def run(self) -> None:
        try:
            from pymavlink import mavutil
        except ImportError:
            logger.error(
                "pymavlink not installed. Run: pip install pymavlink"
            )
            return

        # Connect to flight controller
        logger.info("[%s] Connecting to FC on %s @ %d baud…",
                    self._drone_id, self._fc_port, self._fc_baud)
        loop = asyncio.get_event_loop()
        self._fc = await loop.run_in_executor(
            None,
            lambda: mavutil.mavlink_connection(
                self._fc_port,
                baud=self._fc_baud,
                autoreconnect=True,
            ),
        )
        # Wait for FC heartbeat
        await loop.run_in_executor(None, self._fc.wait_heartbeat)
        logger.info(
            "[%s] FC heartbeat received  system=%d  component=%d",
            self._drone_id,
            self._fc.target_system,
            self._fc.target_component,
        )

        # Open P900 serial
        import serial_asyncio
        reader, self._p900_writer = await serial_asyncio.open_serial_connection(
            url=self._p900_port, baudrate=self._p900_baud
        )
        logger.info("[%s] P900 serial open on %s", self._drone_id, self._p900_port)

        await asyncio.gather(
            self._mavlink_read_loop(),
            self._heartbeat_loop(),
            self._telemetry_loop(),
            self._p900_read_loop(reader),
            self._local_safety_loop(),
        )

    # ------------------------------------------------------------------
    # MAVLink read loop – update internal telemetry state from FC
    # ------------------------------------------------------------------

    async def _mavlink_read_loop(self) -> None:
        loop = asyncio.get_event_loop()
        _WANTED = [
            "GLOBAL_POSITION_INT",
            "BATTERY_STATUS",
            "HEARTBEAT",
            "VFR_HUD",
            "RC_CHANNELS_RAW",
        ]
        while True:
            msg = await loop.run_in_executor(
                None,
                lambda: self._fc.recv_match(
                    type=_WANTED, blocking=True, timeout=0.5
                ),
            )
            if msg is None:
                continue
            self._update_state(msg)

    def _update_state(self, msg) -> None:
        t = msg.get_type()
        if t == "GLOBAL_POSITION_INT":
            self._lat          = msg.lat / 1e7
            self._lon          = msg.lon / 1e7
            self._alt_m        = msg.relative_alt / 1000.0   # mm → m
            self._heading_deg  = msg.hdg / 100.0             # cdeg → deg
        elif t == "VFR_HUD":
            self._ground_speed = msg.groundspeed
        elif t == "BATTERY_STATUS":
            if msg.battery_remaining >= 0:
                self._battery_pct = float(msg.battery_remaining)
        elif t == "HEARTBEAT" and msg.get_srcSystem() == self._fc.target_system:
            from pymavlink import mavutil
            self._armed = bool(
                msg.base_mode & _MAV_MODE_FLAG_SAFETY_ARMED
            )
            self._mode  = self._infer_mode(msg)
        elif t == "RC_CHANNELS_RAW":
            # RSSI channel (channel 8 by convention; 0–255 from receiver)
            rssi_raw = getattr(msg, "rssi", 0)
            self._rssi = int(-120 + (rssi_raw / 255.0) * 80)   # map to dBm

    def _infer_mode(self, hb_msg) -> str:
        armed = bool(hb_msg.base_mode & _MAV_MODE_FLAG_SAFETY_ARMED)
        if not armed:
            return "idle"
        custom = hb_msg.custom_mode
        return _ARDU_MODE.get(custom, "mission")

    def _altitude_band(self) -> str:
        if self._alt_m < 55:
            return "LOW"
        if self._alt_m < 85:
            return "MID"
        return "HIGH"

    # ------------------------------------------------------------------
    # Heartbeat loop – 1 Hz to GCS
    # ------------------------------------------------------------------

    async def _heartbeat_loop(self) -> None:
        while True:
            self._seq += 1
            msg = HeartbeatMessage(
                source_id=self._drone_id,
                target_id=self._gcs_id,
                mode=self._mode,
                role=self._role,
                battery_pct=self._battery_pct,
                altitude_m=self._alt_m,
                lat=self._lat,
                lon=self._lon,
                rssi=self._rssi,
                link_quality=1.0,
                sequence=self._seq,
            )
            await self._p900_send(msg)
            await asyncio.sleep(self.HEARTBEAT_INTERVAL_S)

    # ------------------------------------------------------------------
    # Telemetry loop – 0.5 Hz to GCS
    # ------------------------------------------------------------------

    async def _telemetry_loop(self) -> None:
        await asyncio.sleep(1.5)   # stagger from heartbeat
        while True:
            self._seq += 1
            msg = TelemetrySummaryMessage(
                source_id=self._drone_id,
                target_id=self._gcs_id,
                mode=self._mode,
                role=self._role,
                battery_pct=self._battery_pct,
                altitude_m=self._alt_m,
                lat=self._lat,
                lon=self._lon,
                heading_deg=self._heading_deg,
                ground_speed_ms=self._ground_speed,
                altitude_band=self._altitude_band(),
                sequence=self._seq,
            )
            await self._p900_send(msg)
            await asyncio.sleep(self.TELEMETRY_INTERVAL_S)

    # ------------------------------------------------------------------
    # P900 read loop – receive FxUAV commands from GCS
    # ------------------------------------------------------------------

    async def _p900_read_loop(self, reader) -> None:
        while True:
            try:
                chunk = await reader.read(512)
            except Exception as exc:
                logger.error("[%s] P900 read error: %s", self._drone_id, exc)
                await asyncio.sleep(0.5)
                continue

            for frame_bytes in self._decoder.feed(chunk):
                try:
                    data = json.loads(frame_bytes.decode("utf-8"))
                    fxuav_msg = message_from_dict(data)
                except Exception as exc:
                    logger.warning("[%s] Frame decode error: %s", self._drone_id, exc)
                    continue

                # Idempotency guard
                if fxuav_msg.msg_id in self._processed_msg_ids:
                    continue
                self._processed_msg_ids.add(fxuav_msg.msg_id)
                # Keep set bounded
                if len(self._processed_msg_ids) > 500:
                    self._processed_msg_ids.pop()

                # Only handle messages addressed to this drone or broadcast
                if (
                    fxuav_msg.target_id not in (self._drone_id, None)
                    and not fxuav_msg.broadcast
                ):
                    continue

                # Reset local safety timer on any valid GCS message
                self._last_gcs_msg_time = time.monotonic()
                self._local_hold_active = False
                self._local_rtl_active  = False

                await self._dispatch(fxuav_msg)

    async def _dispatch(self, msg) -> None:
        from protocol.messages import (
            MissionCommandMessage,
            SafetyOverrideMessage,
            RoleChangeMessage,
            FormationCommandMessage,
        )
        if isinstance(msg, MissionCommandMessage):
            await self._handle_mission_command(msg)
        elif isinstance(msg, SafetyOverrideMessage):
            await self._handle_safety_override(msg)
        elif isinstance(msg, RoleChangeMessage):
            self._role = msg.new_role
            logger.info("[%s] Role → %s", self._drone_id, self._role)
        elif isinstance(msg, FormationCommandMessage):
            # Update role based on formation command
            for offset_entry in msg.offsets:
                if offset_entry.drone_id == self._drone_id:
                    self._role = "follower"
            if msg.leader_id == self._drone_id:
                self._role = "leader"
            if msg.relay_id == self._drone_id:
                self._role = "relay"
            logger.info("[%s] Formation role → %s", self._drone_id, self._role)

    # ------------------------------------------------------------------
    # Command handlers
    # ------------------------------------------------------------------

    async def _handle_mission_command(self, msg) -> None:
        loop    = asyncio.get_event_loop()
        cmd     = msg.command
        params  = msg.params or {}

        logger.info("[%s] CMD: %s  params=%s", self._drone_id, cmd, params)

        if cmd == "arm":
            await loop.run_in_executor(None, self._fc_arm)
        elif cmd == "disarm":
            await loop.run_in_executor(None, self._fc_disarm)
        elif cmd == "takeoff":
            alt = float(params.get("altitude_m", 40.0))
            await loop.run_in_executor(None, lambda: self._fc_takeoff(alt))
        elif cmd == "land":
            await loop.run_in_executor(None, self._fc_land)
        elif cmd in ("rtl", "return_to_launch"):
            await loop.run_in_executor(None, self._fc_rtl)
        elif cmd in ("hold", "pause", "abort"):
            await loop.run_in_executor(None, self._fc_loiter)
        elif cmd == "resume":
            await loop.run_in_executor(None, self._fc_auto)
        elif cmd == "goto_waypoint":
            lat = float(params.get("lat", self._lat))
            lon = float(params.get("lon", self._lon))
            alt = float(params.get("alt_m", self._alt_m))
            await loop.run_in_executor(None, lambda: self._fc_goto(lat, lon, alt))
        elif cmd == "upload_mission":
            waypoints = params.get("waypoints", [])
            await loop.run_in_executor(
                None, lambda: self._fc_upload_mission(waypoints)
            )
        else:
            logger.warning("[%s] Unknown command: %s", self._drone_id, cmd)

        if msg.ack_required:
            await self._send_ack(msg.msg_id, accepted=True)

    async def _handle_safety_override(self, msg) -> None:
        loop   = asyncio.get_event_loop()
        action = msg.action
        logger.warning("[%s] SAFETY OVERRIDE: %s (%s)", self._drone_id, action, msg.reason)

        if action == "emergency_hold":
            await loop.run_in_executor(None, self._fc_loiter)
        elif action == "rtl":
            await loop.run_in_executor(None, self._fc_rtl)
        elif action == "land":
            await loop.run_in_executor(None, self._fc_land)
        elif action == "disarm":
            await loop.run_in_executor(None, self._fc_disarm)

        if msg.ack_required:
            await self._send_ack(msg.msg_id, accepted=True)

    # ------------------------------------------------------------------
    # Local safety loop (Layer A) – no GCS comms → autonomous fallback
    # ------------------------------------------------------------------

    async def _local_safety_loop(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            elapsed = time.monotonic() - self._last_gcs_msg_time

            if self._mode in ("idle", "landed"):
                continue

            if (
                elapsed >= self.LOCAL_RTL_TIMEOUT_S
                and not self._local_rtl_active
            ):
                self._local_rtl_active = True
                logger.warning(
                    "[%s] No GCS contact for %.0fs → LOCAL RTL",
                    self._drone_id, elapsed,
                )
                loop = asyncio.get_event_loop()
                await loop.run_in_executor(None, self._fc_rtl)

            elif (
                elapsed >= self.LOCAL_HOLD_TIMEOUT_S
                and not self._local_hold_active
                and not self._local_rtl_active
            ):
                self._local_hold_active = True
                logger.warning(
                    "[%s] No GCS contact for %.0fs → LOCAL HOLD",
                    self._drone_id, elapsed,
                )
                loop = asyncio.get_event_loop()
                await loop.run_in_executor(None, self._fc_loiter)

    # ------------------------------------------------------------------
    # MAVLink command helpers (blocking – run in executor)
    # ------------------------------------------------------------------

    def _fc_arm(self) -> None:
        from pymavlink import mavutil
        self._fc.mav.command_long_send(
            self._fc.target_system, self._fc.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0,
        )
        self._fc.motors_armed_wait()
        logger.info("[%s] ARMED", self._drone_id)

    def _fc_disarm(self) -> None:
        from pymavlink import mavutil
        self._fc.mav.command_long_send(
            self._fc.target_system, self._fc.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 0, 0, 0, 0, 0, 0, 0,
        )
        logger.info("[%s] DISARMED", self._drone_id)

    def _fc_takeoff(self, alt_m: float) -> None:
        from pymavlink import mavutil
        self._fc.set_mode("GUIDED")
        time.sleep(0.3)
        self._fc.mav.command_long_send(
            self._fc.target_system, self._fc.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, float("nan"), float("nan"), float("nan"), alt_m,
        )
        logger.info("[%s] TAKEOFF → %.1f m", self._drone_id, alt_m)

    def _fc_land(self) -> None:
        self._fc.set_mode("LAND")
        logger.info("[%s] LAND", self._drone_id)

    def _fc_rtl(self) -> None:
        self._fc.set_mode("RTL")
        logger.info("[%s] RTL", self._drone_id)

    def _fc_loiter(self) -> None:
        self._fc.set_mode("LOITER")
        logger.info("[%s] LOITER (hold)", self._drone_id)

    def _fc_auto(self) -> None:
        self._fc.set_mode("AUTO")
        logger.info("[%s] AUTO (resume mission)", self._drone_id)

    def _fc_goto(self, lat: float, lon: float, alt_m: float) -> None:
        from pymavlink import mavutil
        self._fc.set_mode("GUIDED")
        self._fc.mav.set_position_target_global_int_send(
            0,                                # time_boot_ms (ignored)
            self._fc.target_system,
            self._fc.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b0000_1111_1111_1000,            # type_mask: position only
            int(lat * 1e7),
            int(lon * 1e7),
            alt_m,
            0, 0, 0,                          # vx vy vz
            0, 0, 0,                          # afx afy afz
            0, 0,                             # yaw yaw_rate
        )
        logger.info("[%s] GOTO (%.6f, %.6f, %.1f m)", self._drone_id, lat, lon, alt_m)

    def _fc_upload_mission(self, waypoints: list) -> None:
        """Upload a waypoint list to the FC in AUTO mode."""
        from pymavlink import mavutil
        count = len(waypoints)
        if count == 0:
            return

        # Tell FC how many items to expect
        self._fc.mav.mission_count_send(
            self._fc.target_system, self._fc.target_component, count,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
        )

        for i, wp in enumerate(waypoints):
            # Wait for MISSION_REQUEST
            req = self._fc.recv_match(type="MISSION_REQUEST", blocking=True, timeout=5)
            if req is None:
                logger.error("[%s] Mission upload: no MISSION_REQUEST for item %d", self._drone_id, i)
                return
            self._fc.mav.mission_item_int_send(
                self._fc.target_system, self._fc.target_component,
                i,                                               # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0,                                               # current
                1,                                               # autocontinue
                0, 0, 0, float("nan"),                           # params 1-4
                int(wp["lat"] * 1e7),
                int(wp["lon"] * 1e7),
                float(wp.get("alt_m", 40.0)),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )

        # Wait for ACK
        ack = self._fc.recv_match(type="MISSION_ACK", blocking=True, timeout=5)
        if ack and ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED:
            logger.info("[%s] Mission upload OK (%d waypoints)", self._drone_id, count)
        else:
            logger.error("[%s] Mission upload FAILED: %s", self._drone_id, ack)

        # Switch to AUTO to start the mission
        self._fc.set_mode("AUTO")

    # ------------------------------------------------------------------
    # P900 send helper
    # ------------------------------------------------------------------

    async def _p900_send(self, msg) -> None:
        payload = json.dumps(msg.to_dict()).encode("utf-8")
        frame   = encode(payload)
        self._p900_writer.write(frame)
        await self._p900_writer.drain()

    async def _send_ack(self, for_msg_id: str, accepted: bool) -> None:
        ack = MissionAckMessage(
            source_id=self._drone_id,
            target_id=self._gcs_id,
            ack_for_msg_id=for_msg_id,
            accepted=accepted,
        )
        await self._p900_send(ack)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def _load_config(path: str) -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


async def _main(config_path: str) -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)-8s %(name)s  %(message)s",
        datefmt="%H:%M:%S",
    )
    config = _load_config(config_path)
    agent  = MAVLinkAgent(config)
    await agent.run()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="FxUAV MAVLink Bridge")
    parser.add_argument(
        "--config",
        default=os.path.join(os.path.dirname(__file__), "mavlink_config.yaml"),
        help="Path to mavlink_config.yaml",
    )
    args = parser.parse_args()
    try:
        asyncio.run(_main(args.config))
    except KeyboardInterrupt:
        logger.info("Agent shutdown")
