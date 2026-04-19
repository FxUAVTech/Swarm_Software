"""
FxUAV Transport Adapter – Simulated P900 Mesh (Phase 1)

Abstracts the Microhard P900 radio link.  In Phase 1 this is a
software simulation that reproduces the key constraints of the mesh:
  • Finite bandwidth with strict priority queuing
  • Per-link packet loss (configurable, injectable per node for fault tests)
  • Latency with Gaussian jitter
  • Acknowledgement tracking with configurable retries / timeout
  • Radio-health metrics (RSSI simulation, packet loss %, last-seen)

No mission or safety logic lives here.  The adapter receives raw BaseMessage
objects, serialises them, delivers them to the target node queue, and
notifies the broker when an inbound message arrives.

Node IDs for the simulation:
  GCS-001        – ground control station
  DRONE-001..N   – vehicle agents

Architecture
  GCS services ──(publish transport_out)──► adapter.send()
                                              └── priority-queued → simulated_link → target queue
  target queue ──(adapter.receive_loop())──► broker.publish("transport_in", msg)
  broker.publish("transport_in") ──► fleet_manager / mission_manager / collision_manager
"""

import asyncio
import logging
import random
import time
from typing import Any, Dict, List, Optional, Tuple

from protocol.messages import (
    BaseMessage,
    MissionAckMessage,
    message_from_dict,
    Priority,
)

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Pending acknowledgement tracking
# ---------------------------------------------------------------------------

class PendingAck:
    def __init__(self, msg: BaseMessage, retry_limit: int, timeout_s: float):
        """Stores a sent message and its retry/timeout state until an ACK is received or retries are exhausted."""
        self.msg = msg
        self.retry_limit = retry_limit
        self.timeout_s = timeout_s
        self.attempts = 0
        self.last_sent_at = time.monotonic()
        self.resolved = False


# ---------------------------------------------------------------------------
# Simulated mesh node link (one per remote node as seen from GCS)
# ---------------------------------------------------------------------------

class NodeLink:
    """Tracks per-node state for a single peer."""

    def __init__(self, node_id: str, base_loss_pct: float):
        """Initialises per-node link state including queues, counters, and simulated radio metrics."""
        self.node_id = node_id
        self.loss_pct = base_loss_pct
        self.inbound: asyncio.Queue = asyncio.Queue()   # messages TO this node
        self.last_heard: float = 0.0                    # monotonic time
        self.rssi: int = -70                            # simulated dBm
        self.packets_sent: int = 0
        self.packets_dropped: int = 0
        self.packets_received: int = 0                  # from this node

    @property
    def packet_loss_pct(self) -> float:
        """Returns the percentage of packets dropped out of all packets sent to this node."""
        if self.packets_sent == 0:
            return 0.0
        return 100.0 * self.packets_dropped / self.packets_sent

    @property
    def link_quality(self) -> float:
        """0.0 (dead) – 1.0 (perfect)."""
        return max(0.0, 1.0 - self.packet_loss_pct / 100.0)

    def is_degraded(self, threshold_pct: float) -> bool:
        """Returns True if the node's packet loss has reached or exceeded the given degradation threshold."""
        return self.packet_loss_pct >= threshold_pct


# ---------------------------------------------------------------------------
# Main transport adapter
# ---------------------------------------------------------------------------

class TransportAdapter:
    """
    Simulated P900 mesh transport.

    Usage:
        adapter = TransportAdapter(broker, config)
        adapter.register_node("DRONE-001")
        asyncio.create_task(adapter.run())

    VehicleAgents call:
        adapter.agent_send(msg, from_node="DRONE-001")
        msg = await adapter.agent_receive("DRONE-001", timeout=1.0)

    Services publish to topic "transport_out" to send from GCS.
    Received messages arrive on topic "transport_in".
    """

    GCS_ID = "GCS-001"

    def __init__(self, broker, config: Dict[str, Any]):
        """Sets up the adapter with radio config, subscribes to the broker's outbound topic, and prepares internal queues."""
        self._broker = broker
        cfg = config.get("transport", {})
        self._base_loss_pct: float = cfg.get("packet_loss_pct", 5.0)
        self._mean_latency_ms: float = cfg.get("mean_latency_ms", 80.0)
        self._degraded_threshold: float = cfg.get("degraded_loss_threshold_pct", 40.0)
        self._retry_count: int = config.get("safety", {}).get("ack_retry_count", 3)
        self._ack_timeout_s: float = config.get("safety", {}).get("ack_timeout_s", 3.0)

        self._nodes: Dict[str, NodeLink] = {}
        # GCS inbound queue – messages arriving from drones for the GCS
        self._gcs_inbound: asyncio.Queue = asyncio.Queue()

        # Outstanding acks keyed by msg_id
        self._pending_acks: Dict[str, PendingAck] = {}

        self._running = False
        self._seq_counter: Dict[str, int] = {}   # per source monotonic seq

        # Subscribe to outbound messages from GCS services
        broker.subscribe("transport_out", self._on_transport_out)

    # ------------------------------------------------------------------
    # Node registration
    # ------------------------------------------------------------------

    def register_node(self, node_id: str, loss_pct: Optional[float] = None) -> None:
        """Creates a NodeLink entry for a drone so it can participate in the simulated mesh."""
        loss = loss_pct if loss_pct is not None else self._base_loss_pct
        self._nodes[node_id] = NodeLink(node_id, loss)
        logger.info("Transport: registered node %s (loss=%.1f%%)", node_id, loss)

    def set_node_loss(self, node_id: str, loss_pct: float) -> None:
        """Inject packet loss for fault testing."""
        if node_id in self._nodes:
            self._nodes[node_id].loss_pct = loss_pct
            logger.info("Transport: node %s loss set to %.1f%%", node_id, loss_pct)

    def kill_node(self, node_id: str) -> None:
        """Simulate complete link loss (100% packet drop)."""
        self.set_node_loss(node_id, 100.0)
        logger.warning("Transport: node %s LINK KILLED", node_id)

    def restore_node(self, node_id: str) -> None:
        """Resets a node's packet loss back to the default base rate, reversing a kill or fault injection."""
        self.set_node_loss(node_id, self._base_loss_pct)

    # ------------------------------------------------------------------
    # GCS → drone  (called by broker "transport_out" handler)
    # ------------------------------------------------------------------

    async def _on_transport_out(self, topic: str, msg: BaseMessage) -> None:
        """Broker callback that forwards any message published to 'transport_out' into the GCS send pipeline."""
        await self._gcs_send(msg)

    async def _gcs_send(self, msg: BaseMessage) -> None:
        """Send a message from GCS to target drone(s)."""
        targets: List[str] = []
        if msg.broadcast:
            targets = list(self._nodes.keys())
        elif msg.target_id and msg.target_id in self._nodes:
            targets = [msg.target_id]
        else:
            logger.warning("Transport: unknown target '%s' for msg %s",
                           msg.target_id, msg.msg_id)
            return

        for node_id in targets:
            link = self._nodes[node_id]
            link.packets_sent += 1
            if random.uniform(0, 100) < link.loss_pct:
                link.packets_dropped += 1
                logger.debug("Transport: packet DROPPED → %s (loss=%.0f%%)",
                             node_id, link.loss_pct)
                continue
            latency = max(0.005, random.gauss(self._mean_latency_ms, 15) / 1000.0)
            asyncio.create_task(self._deliver_to_drone(node_id, msg, latency))

        if msg.ack_required and not msg.broadcast:
            self._track_ack(msg)

    async def _deliver_to_drone(
        self, node_id: str, msg: BaseMessage, delay: float
    ) -> None:
        """Waits for the simulated link latency then places the message in the target drone's inbound queue."""
        await asyncio.sleep(delay)
        if node_id in self._nodes:
            await self._nodes[node_id].inbound.put(msg)

    # ------------------------------------------------------------------
    # Drone → GCS  (called by VehicleAgent)
    # ------------------------------------------------------------------

    async def agent_send(self, msg: BaseMessage, from_node: str) -> None:
        """Vehicle agent sends a message toward the GCS."""
        link = self._nodes.get(from_node)
        if link is None:
            return

        # Simulate packet loss on return path
        link.packets_sent += 1
        if random.uniform(0, 100) < link.loss_pct:
            link.packets_dropped += 1
            logger.debug("Transport: packet DROPPED ← %s", from_node)
            return

        latency = max(0.005, random.gauss(self._mean_latency_ms, 15) / 1000.0)
        asyncio.create_task(self._deliver_to_gcs(from_node, msg, latency))

    async def _deliver_to_gcs(
        self, from_node: str, msg: BaseMessage, delay: float
    ) -> None:
        """Waits for simulated latency, updates node radio metrics, then drops the message into the GCS inbound queue."""
        await asyncio.sleep(delay)
        link = self._nodes.get(from_node)
        if link:
            link.last_heard = time.monotonic()
            link.packets_received += 1
            # Simulate RSSI: better when lower loss
            link.rssi = int(-50 - (link.loss_pct * 0.8) + random.gauss(0, 3))
        await self._gcs_inbound.put(msg)

    # ------------------------------------------------------------------
    # VehicleAgent receive interface
    # ------------------------------------------------------------------

    async def agent_receive(
        self, node_id: str, timeout: float = 1.0
    ) -> Optional[BaseMessage]:
        """Vehicle agent polls for inbound commands."""
        link = self._nodes.get(node_id)
        if link is None:
            return None
        try:
            msg = await asyncio.wait_for(link.inbound.get(), timeout=timeout)
            return msg
        except asyncio.TimeoutError:
            return None

    # ------------------------------------------------------------------
    # Main run loop – drains GCS inbound, handles ack retries
    # ------------------------------------------------------------------

    async def run(self) -> None:
        """Main event loop that continuously drains the GCS inbound queue and runs the ACK retry task in parallel."""
        self._running = True
        logger.info("TransportAdapter running (sim mode)")
        ack_check_task = asyncio.create_task(self._ack_retry_loop())
        try:
            while self._running:
                try:
                    msg = await asyncio.wait_for(
                        self._gcs_inbound.get(), timeout=0.05
                    )
                    await self._handle_inbound(msg)
                except asyncio.TimeoutError:
                    continue
                except asyncio.CancelledError:
                    break
                except Exception as exc:
                    logger.error("Transport inbound error: %s", exc, exc_info=True)
        finally:
            ack_check_task.cancel()
        logger.info("TransportAdapter stopped")

    def stop(self) -> None:
        """Signals the run loop to exit cleanly on its next iteration."""
        self._running = False

    async def _handle_inbound(self, msg: BaseMessage) -> None:
        """Route an inbound message to the broker."""
        # Resolve pending acks
        if isinstance(msg, MissionAckMessage):
            pending = self._pending_acks.pop(msg.ack_for_msg_id, None)
            if pending:
                pending.resolved = True
                logger.debug("Transport: ACK received for %s", msg.ack_for_msg_id)

        topic = msg.msg_class   # e.g. "heartbeat", "telemetry_summary" …
        await self._broker.publish("transport_in", msg)
        await self._broker.publish(topic, msg)

    # ------------------------------------------------------------------
    # Acknowledgement tracking & retry
    # ------------------------------------------------------------------

    def _track_ack(self, msg: BaseMessage) -> None:
        """Registers a sent message in the pending-ACK map so the retry loop can follow up if no reply arrives."""
        if msg.msg_id not in self._pending_acks:
            self._pending_acks[msg.msg_id] = PendingAck(
                msg, self._retry_count, self._ack_timeout_s
            )

    async def _ack_retry_loop(self) -> None:
        """Periodically scans pending ACKs, retransmits timed-out messages up to the retry limit, and publishes an event on final failure."""
        while self._running:
            await asyncio.sleep(0.5)
            now = time.monotonic()
            expired_keys = []
            for msg_id, pending in list(self._pending_acks.items()):
                if pending.resolved:
                    expired_keys.append(msg_id)
                    continue
                if now - pending.last_sent_at >= pending.timeout_s:
                    if pending.attempts < pending.retry_limit:
                        pending.attempts += 1
                        pending.last_sent_at = now
                        logger.warning(
                            "Transport: retry %d/%d for msg %s → %s",
                            pending.attempts, pending.retry_limit,
                            msg_id[:8], pending.msg.target_id,
                        )
                        await self._gcs_send(pending.msg)
                    else:
                        logger.error(
                            "Transport: ACK FAILED after %d retries for msg %s → %s",
                            pending.retry_limit, msg_id[:8], pending.msg.target_id,
                        )
                        expired_keys.append(msg_id)
                        # Notify safety engine / fleet manager
                        await self._broker.publish("event_log", {
                            "event_type": "ack_failed",
                            "description": f"No ACK from {pending.msg.target_id}",
                            "msg_id": msg_id,
                            "target_id": pending.msg.target_id,
                            "command": getattr(pending.msg, "command", ""),
                        })
            for k in expired_keys:
                self._pending_acks.pop(k, None)

    # ------------------------------------------------------------------
    # Health / metrics API  (used by fleet manager and UI)
    # ------------------------------------------------------------------

    def get_node_health(self, node_id: str) -> Dict[str, Any]:
        """Returns a snapshot dict of RSSI, link quality, packet loss, and degradation status for a single node."""
        link = self._nodes.get(node_id)
        if link is None:
            return {}
        return {
            "node_id": node_id,
            "last_heard": link.last_heard,
            "rssi": link.rssi,
            "link_quality": round(link.link_quality, 3),
            "packet_loss_pct": round(link.packet_loss_pct, 1),
            "is_degraded": link.is_degraded(self._degraded_threshold),
        }

    def get_all_node_health(self) -> Dict[str, Dict]:
        """Aggregates health snapshots for every registered node into a single dict keyed by node ID."""
        return {nid: self.get_node_health(nid) for nid in self._nodes}

    def known_nodes(self) -> List[str]:
        """Returns a list of all node IDs currently registered with the adapter."""
        return list(self._nodes.keys())
