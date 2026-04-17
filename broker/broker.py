"""
FxUAV Internal Message Broker (Phase 1)

All inter-service communication goes through here.
Services subscribe to topics and publish messages.
This keeps transport concerns separate from mission / safety concerns.

Topics used in Phase 1:
  heartbeat          – HeartbeatMessage from drones
  telemetry          – TelemetrySummaryMessage from drones
  mission_command    – MissionCommandMessage from GCS services → transport
  mission_ack        – MissionAckMessage from drones
  role_change        – RoleChangeMessage GCS → drone
  conflict_warning   – ConflictWarningMessage collision_manager → drone/UI
  safety_override    – SafetyOverrideMessage safety_engine/operator → drone
  event_log          – EventLogMessage (diagnostics)
  topology_update    – TopologyUpdateMessage fleet_manager → UI
  transport_in       – raw messages received from the transport adapter
  transport_out      – messages to be sent via transport adapter
  ui_push            – JSON-serialisable dicts to push to WebSocket clients
"""

import asyncio
import logging
from collections import defaultdict
from typing import Any, Callable, Dict, List

logger = logging.getLogger(__name__)


class MessageBroker:
    """
    Lightweight async pub/sub broker.

    Subscribers are async callables: async def handler(topic: str, message: Any)
    Wildcard subscribers (topic="*") receive every message.
    """

    def __init__(self):
        self._subscribers: Dict[str, List[Callable]] = defaultdict(list)
        self._queue: asyncio.Queue = asyncio.Queue()
        self._running: bool = False

    # ------------------------------------------------------------------
    # Subscription management
    # ------------------------------------------------------------------

    def subscribe(self, topic: str, handler: Callable) -> None:
        self._subscribers[topic].append(handler)
        logger.debug("Broker: subscribed %s to topic '%s'", handler, topic)

    def unsubscribe(self, topic: str, handler: Callable) -> None:
        handlers = self._subscribers.get(topic, [])
        if handler in handlers:
            handlers.remove(handler)

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------

    async def publish(self, topic: str, message: Any) -> None:
        """Enqueue a message for async delivery to all subscribers."""
        await self._queue.put((topic, message))

    def publish_sync(self, topic: str, message: Any) -> None:
        """
        Thread-safe publish from synchronous code.
        Only works when the event loop is already running.
        """
        loop = asyncio.get_event_loop()
        loop.call_soon_threadsafe(self._queue.put_nowait, (topic, message))

    # ------------------------------------------------------------------
    # Dispatch loop
    # ------------------------------------------------------------------

    async def run(self) -> None:
        self._running = True
        logger.info("MessageBroker started")
        while self._running:
            try:
                topic, message = await asyncio.wait_for(
                    self._queue.get(), timeout=0.1
                )
                await self._dispatch(topic, message)
                self._queue.task_done()
            except asyncio.TimeoutError:
                continue
            except asyncio.CancelledError:
                break
            except Exception as exc:
                logger.error("Broker dispatch error: %s", exc, exc_info=True)
        logger.info("MessageBroker stopped")

    def stop(self) -> None:
        self._running = False

    # ------------------------------------------------------------------
    # Internal dispatch
    # ------------------------------------------------------------------

    async def _dispatch(self, topic: str, message: Any) -> None:
        handlers = list(self._subscribers.get(topic, []))
        handlers += list(self._subscribers.get("*", []))

        for handler in handlers:
            try:
                if asyncio.iscoroutinefunction(handler):
                    await handler(topic, message)
                else:
                    handler(topic, message)
            except Exception as exc:
                logger.error(
                    "Broker handler error [topic=%s handler=%s]: %s",
                    topic, handler, exc, exc_info=True,
                )
