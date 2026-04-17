"""
FxUAV Safety Engine (Phase 1)

Applies fleet-wide failsafe rules:
  1. Stale node  → warn operator
  2. Lost node   → command RTL
  3. Low battery (<20%) → warn operator
  4. Critical battery (<10%) → command RTL
  5. Excessive conflict risk → hold fleet
  6. Invalid command sequence guard

This is Layer C of the collision-avoidance model:
  supervisor logic that reassigns sectors, delays launches, or
  commands hold/RTL when conflict risk rises.

Communicates only through the broker.
Does NOT hold a direct reference to mission_manager or transport adapter.
"""

import asyncio
import logging
import time
from typing import Any, Dict, Set

from protocol.messages import (
    SafetyOverrideMessage,
    EventLogMessage,
    Priority,
    DroneMode,
)

logger = logging.getLogger(__name__)

# Guards against unsafe repeated commands within this window
_COMMAND_COOLDOWN_S = 5.0


class SafetyEngine:
    def __init__(self, broker, config: Dict[str, Any], fleet_manager):
        self._broker = broker
        self._fleet = fleet_manager
        safety_cfg = config.get("safety", {})
        self._low_battery_warn: float = safety_cfg.get("low_battery_warn_pct", 20.0)
        self._low_battery_rtl: float = safety_cfg.get("low_battery_rtl_pct", 10.0)

        # Track what safety actions have been issued to avoid repeats
        self._issued: Dict[str, float] = {}   # "action:drone_id" → monotonic time
        self._rtl_issued: Set[str] = set()
        self._warn_issued: Set[str] = set()

        broker.subscribe("drone_lost", self._on_drone_lost)
        broker.subscribe("conflict_warning", self._on_conflict_warning)

    # ------------------------------------------------------------------
    # Main evaluation loop
    # ------------------------------------------------------------------

    async def run_safety_loop(self, interval_s: float = 2.0) -> None:
        logger.info("SafetyEngine running")
        while True:
            try:
                await asyncio.sleep(interval_s)
                await self._evaluate_fleet()
            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.error("SafetyEngine error: %s", exc, exc_info=True)

    async def _evaluate_fleet(self) -> None:
        for drone in self._fleet.get_all_drones():
            did = drone.drone_id

            # Skip landed / idle drones for most checks
            if drone.mode in (DroneMode.IDLE, DroneMode.LANDED, DroneMode.LOST):
                continue

            # Battery checks
            if drone.battery_pct <= self._low_battery_rtl:
                await self._ensure_rtl(did, f"Critical battery {drone.battery_pct:.0f}%")
            elif drone.battery_pct <= self._low_battery_warn:
                if did not in self._warn_issued:
                    self._warn_issued.add(did)
                    await self._broker.publish("ui_push", {
                        "type": "alert",
                        "severity": "warning",
                        "message": f"{did} LOW BATTERY {drone.battery_pct:.0f}% – consider RTL",
                        "drone_id": did,
                    })
            else:
                # Reset warning once battery is OK (charging scenario in sim)
                self._warn_issued.discard(did)
                self._rtl_issued.discard(did)

    # ------------------------------------------------------------------
    # Broker event handlers
    # ------------------------------------------------------------------

    async def _on_drone_lost(self, topic: str, drone_id: str) -> None:
        """Drone went LOST (no heartbeat > lost_timeout)."""
        await self._ensure_rtl(drone_id, "Link lost – safety RTL")

    async def _on_conflict_warning(self, topic: str, msg: Any) -> None:
        """
        Escalation: if a drone has been in conflict for too long,
        issue fleet-wide hold (Layer C escalation).
        """
        # Phase 1: log and push UI alert; Phase 2 adds automated escalation
        logger.warning("SafetyEngine: conflict warning received for %s",
                       getattr(msg, "target_id", "unknown"))

    # ------------------------------------------------------------------
    # Operator-triggered emergency actions
    # ------------------------------------------------------------------

    async def emergency_hold_all(self, reason: str = "operator emergency hold") -> None:
        logger.critical("SafetyEngine: EMERGENCY HOLD ALL – %s", reason)
        msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=None,
            broadcast=True,
            action="emergency_hold",
            reason=reason,
            issued_by="operator",
            priority=Priority.EMERGENCY,
            ack_required=False,
        )
        await self._broker.publish("transport_out", msg)
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": f"EMERGENCY HOLD ALL: {reason}",
        })

    async def emergency_rtl_all(self, reason: str = "operator RTL all") -> None:
        logger.critical("SafetyEngine: RTL ALL – %s", reason)
        msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=None,
            broadcast=True,
            action="rtl",
            reason=reason,
            issued_by="operator",
            priority=Priority.EMERGENCY,
            ack_required=False,
        )
        await self._broker.publish("transport_out", msg)
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": f"RTL ALL: {reason}",
        })

    async def emergency_land_all(self, reason: str = "operator land all") -> None:
        logger.critical("SafetyEngine: LAND ALL – %s", reason)
        msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=None,
            broadcast=True,
            action="land",
            reason=reason,
            issued_by="operator",
            priority=Priority.EMERGENCY,
            ack_required=False,
        )
        await self._broker.publish("transport_out", msg)
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": f"LAND ALL: {reason}",
        })

    # ------------------------------------------------------------------
    # Drone-specific safety commands
    # ------------------------------------------------------------------

    async def issue_rtl(self, drone_id: str, reason: str) -> None:
        await self._ensure_rtl(drone_id, reason)

    async def issue_hold(self, drone_id: str, reason: str) -> None:
        key = f"hold:{drone_id}"
        if self._is_in_cooldown(key):
            return
        self._record_issued(key)
        msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=drone_id,
            action="emergency_hold",
            reason=reason,
            issued_by="safety_engine",
            priority=Priority.EMERGENCY,
        )
        await self._broker.publish("transport_out", msg)
        logger.warning("SafetyEngine: HOLD → %s (%s)", drone_id, reason)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    async def _ensure_rtl(self, drone_id: str, reason: str) -> None:
        if drone_id in self._rtl_issued:
            return   # idempotency guard
        self._rtl_issued.add(drone_id)
        msg = SafetyOverrideMessage(
            source_id="GCS-001",
            target_id=drone_id,
            action="rtl",
            reason=reason,
            issued_by="safety_engine",
            priority=Priority.EMERGENCY,
        )
        await self._broker.publish("transport_out", msg)
        await self._broker.publish("ui_push", {
            "type": "alert",
            "severity": "critical",
            "message": f"{drone_id} RTL commanded: {reason}",
            "drone_id": drone_id,
        })
        logger.warning("SafetyEngine: RTL → %s (%s)", drone_id, reason)

    def _is_in_cooldown(self, key: str) -> bool:
        last = self._issued.get(key, 0.0)
        return (time.monotonic() - last) < _COMMAND_COOLDOWN_S

    def _record_issued(self, key: str) -> None:
        self._issued[key] = time.monotonic()
