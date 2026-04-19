"""
FxUAV Real P900 Serial Transport Adapter

Replaces the in-memory simulated mesh with actual Microhard P900 radio
communication over a USB-to-serial COM port.

Physical path (GCS side):
    GCS services
      └─► broker "transport_out"
            └─► SerialTransportAdapter._serial_send()
                  └─► JSON frame → COM port → P900 RF TX

    P900 RF RX → COM port → asyncio read loop
      └─► FrameDecoder → message_from_dict()
            └─► broker "transport_in" + broker msg_class topic

Node health is inferred from received telemetry — the RSSI and
link_quality fields that drones embed in HeartbeatMessage /
TelemetrySummaryMessage are used directly.  Unknown source IDs are
auto-registered when first heard, so the operator does not need to
pre-declare the drone roster in this layer.

Simulator compatibility:
    agent_send() and agent_receive() are no-ops here.  They are used
    only by VehicleAgent when running the software simulator.  In real
    deployment the drone companion computers talk over the radio, so
    those paths are not exercised.
"""

import asyncio
import json
import logging
import time
from typing import Any, Dict, List, Optional

try:
    import serial_asyncio
    _SERIAL_AVAILABLE = True
except ImportError:
    _SERIAL_AVAILABLE = False

from protocol.messages import BaseMessage, MissionAckMessage, message_from_dict
from services.transport_adapter.framing import encode, FrameDecoder

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Per-node health tracking
# ---------------------------------------------------------------------------

class NodeHealth:
    """Tracks radio metrics for a single peer node seen on the mesh."""

    def __init__(self, node_id: str) -> None:
        self.node_id = node_id
        self.last_heard: float = 0.0      # monotonic timestamp
        self.rssi: Optional[int] = None   # dBm, as reported by drone
        self.link_quality: Optional[float] = None   # 0.0 – 1.0
        self.messages_received: int = 0
        self.packets_sent: int = 0        # frames written to COM port for this node

    def update(self, rssi: Optional[int], link_quality: Optional[float]) -> None:
        self.last_heard = time.monotonic()
        self.messages_received += 1
        if rssi is not None:
            self.rssi = rssi
        if link_quality is not None:
            self.link_quality = link_quality

    @property
    def age_s(self) -> Optional[float]:
        if self.last_heard == 0.0:
            return None
        return time.monotonic() - self.last_heard

    def to_dict(self) -> Dict[str, Any]:
        age = self.age_s
        # A node is considered degraded if we haven't heard from it in 5 s.
        # This mirrors the fleet manager's stale_timeout.
        is_degraded = age is not None and age > 5.0
        return {
            "node_id": self.node_id,
            "last_heard": self.last_heard,
            "last_heard_age_s": round(age, 1) if age is not None else None,
            "rssi": self.rssi,
            "link_quality": self.link_quality,
            "messages_received": self.messages_received,
            "packets_sent": self.packets_sent,
            "is_degraded": is_degraded,
            # Expose packet_loss_pct as 0 in real mode — we don't simulate drops
            "packet_loss_pct": 0.0,
        }


# ---------------------------------------------------------------------------
# Pending ACK tracker (identical logic to simulated adapter)
# ---------------------------------------------------------------------------

class _PendingAck:
    def __init__(self, msg: BaseMessage, retry_limit: int, timeout_s: float) -> None:
        self.msg = msg
        self.retry_limit = retry_limit
        self.timeout_s = timeout_s
        self.attempts = 0
        self.last_sent_at = time.monotonic()
        self.resolved = False


# ---------------------------------------------------------------------------
# Serial transport adapter
# ---------------------------------------------------------------------------

class SerialTransportAdapter:
    """
    Microhard P900 serial transport adapter for real field operations.

    Drop-in replacement for the simulated TransportAdapter: exposes the
    same public methods so main.py and all GCS services work unchanged.

    Config keys read from config["transport"]:
        serial_port      str   COM port name, e.g. "COM3"   (default "COM3")
        baud_rate        int   baud rate                     (default 115200)
    Config keys read from config["safety"]:
        ack_retry_count  int                                 (default 3)
        ack_timeout_s    float                               (default 3.0)
    """

    GCS_ID = "GCS-001"

    def __init__(self, broker, config: Dict[str, Any]) -> None:
        self._broker = broker
        cfg = config.get("transport", {})
        safety_cfg = config.get("safety", {})

        self._port: str = cfg.get("serial_port", "COM3")
        self._baud: int = int(cfg.get("baud_rate", 115200))
        self._retry_count: int = int(safety_cfg.get("ack_retry_count", 3))
        self._ack_timeout_s: float = float(safety_cfg.get("ack_timeout_s", 3.0))

        self._nodes: Dict[str, NodeHealth] = {}
        self._pending_acks: Dict[str, _PendingAck] = {}
        self._running = False

        # asyncio stream writer set once the port opens
        self._writer: Optional[Any] = None
        self._write_lock: asyncio.Lock = asyncio.Lock()

        # Subscribe to outbound messages from all GCS services
        broker.subscribe("transport_out", self._on_transport_out)

    # ------------------------------------------------------------------
    # Node registration
    # ------------------------------------------------------------------

    def register_node(self, node_id: str, loss_pct: Optional[float] = None) -> None:
        """
        Pre-register an expected peer node.
        Nodes are also auto-registered when first heard, so calling this is
        optional but useful to pre-populate the health table.
        """
        if node_id not in self._nodes:
            self._nodes[node_id] = NodeHealth(node_id)
            logger.info("Serial transport: registered node %s", node_id)

    # Simulation-only methods — no-ops in real mode so simulator code paths
    # that call them don't break when adapter is swapped.

    def set_node_loss(self, node_id: str, loss_pct: float) -> None:
        logger.debug("set_node_loss() ignored in real serial mode")

    def kill_node(self, node_id: str) -> None:
        logger.debug("kill_node() ignored in real serial mode")

    def restore_node(self, node_id: str) -> None:
        logger.debug("restore_node() ignored in real serial mode")

    def known_nodes(self) -> List[str]:
        return list(self._nodes.keys())

    # ------------------------------------------------------------------
    # GCS → drone (outbound)
    # ------------------------------------------------------------------

    async def _on_transport_out(self, topic: str, msg: BaseMessage) -> None:
        """Broker callback — forward every outbound message to the serial port."""
        await self._serial_send(msg)

    async def _serial_send(self, msg: BaseMessage) -> None:
        if self._writer is None:
            logger.error("Serial port not open — cannot send %s", msg.msg_id[:8])
            return
        try:
            payload = json.dumps(msg.to_dict()).encode("utf-8")
            frame = encode(payload)
            async with self._write_lock:
                self._writer.write(frame)
                await self._writer.drain()

            # Update sent counter for target node(s)
            targets = (
                list(self._nodes.keys()) if msg.broadcast
                else ([msg.target_id] if msg.target_id else [])
            )
            for nid in targets:
                if nid in self._nodes:
                    self._nodes[nid].packets_sent += 1

            logger.debug(
                "TX %d B → %s (class=%s id=%s)",
                len(frame),
                msg.target_id or "broadcast",
                msg.msg_class,
                msg.msg_id[:8],
            )

            if msg.ack_required and not msg.broadcast:
                self._track_ack(msg)

        except Exception as exc:
            logger.error("Serial TX error: %s", exc)

    # ------------------------------------------------------------------
    # Simulator compatibility stubs
    # ------------------------------------------------------------------

    async def agent_send(self, msg: BaseMessage, from_node: str) -> None:
        """No-op in real mode (drone companion computers talk over radio)."""
        pass

    async def agent_receive(self, node_id: str, timeout: float = 1.0) -> Optional[BaseMessage]:
        """No-op in real mode — always returns None."""
        return None

    # ------------------------------------------------------------------
    # Inbound handling
    # ------------------------------------------------------------------

    async def _handle_inbound(self, msg: BaseMessage) -> None:
        # Auto-register unknown nodes
        if msg.source_id not in self._nodes:
            self._nodes[msg.source_id] = NodeHealth(msg.source_id)
            logger.info("Serial transport: discovered node %s on mesh", msg.source_id)

        node = self._nodes[msg.source_id]
        node.update(
            rssi=getattr(msg, "rssi", None),
            link_quality=getattr(msg, "link_quality", None),
        )

        # Resolve pending ACKs
        if isinstance(msg, MissionAckMessage):
            pending = self._pending_acks.pop(msg.ack_for_msg_id, None)
            if pending:
                pending.resolved = True
                logger.debug("ACK resolved for msg %s", msg.ack_for_msg_id[:8])

        # Publish to broker so fleet / mission / safety services can react
        await self._broker.publish("transport_in", msg)
        await self._broker.publish(msg.msg_class, msg)

    # ------------------------------------------------------------------
    # ACK tracking & retry
    # ------------------------------------------------------------------

    def _track_ack(self, msg: BaseMessage) -> None:
        if msg.msg_id not in self._pending_acks:
            self._pending_acks[msg.msg_id] = _PendingAck(
                msg, self._retry_count, self._ack_timeout_s
            )

    async def _ack_retry_loop(self) -> None:
        while self._running:
            await asyncio.sleep(0.5)
            now = time.monotonic()
            to_remove: List[str] = []

            for msg_id, pending in list(self._pending_acks.items()):
                if pending.resolved:
                    to_remove.append(msg_id)
                    continue
                if now - pending.last_sent_at < pending.timeout_s:
                    continue
                if pending.attempts < pending.retry_limit:
                    pending.attempts += 1
                    pending.last_sent_at = now
                    logger.warning(
                        "ACK retry %d/%d for msg %s → %s",
                        pending.attempts, pending.retry_limit,
                        msg_id[:8], pending.msg.target_id,
                    )
                    await self._serial_send(pending.msg)
                else:
                    logger.error(
                        "ACK FAILED after %d retries for msg %s → %s",
                        pending.retry_limit, msg_id[:8], pending.msg.target_id,
                    )
                    to_remove.append(msg_id)
                    await self._broker.publish("event_log", {
                        "event_type": "ack_failed",
                        "description": f"No ACK from {pending.msg.target_id}",
                        "msg_id": msg_id,
                        "target_id": pending.msg.target_id,
                        "command": getattr(pending.msg, "command", ""),
                    })

            for k in to_remove:
                self._pending_acks.pop(k, None)

    # ------------------------------------------------------------------
    # Main run loop
    # ------------------------------------------------------------------

    async def run(self) -> None:
        if not _SERIAL_AVAILABLE:
            raise RuntimeError(
                "pyserial-asyncio is not installed.\n"
                "Run:  pip install pyserial-asyncio"
            )

        self._running = True
        logger.info(
            "Opening P900 serial port %s @ %d baud …", self._port, self._baud
        )

        try:
            reader, writer = await serial_asyncio.open_serial_connection(
                url=self._port,
                baudrate=self._baud,
            )
            self._writer = writer
            logger.info("P900 serial port %s OPEN — transport LIVE", self._port)
        except Exception as exc:
            logger.error(
                "Cannot open serial port %s: %s\n"
                "Check: port name in config.yaml, USB cable, driver installed.",
                self._port, exc,
            )
            self._running = False
            return

        decoder = FrameDecoder()
        ack_task = asyncio.create_task(self._ack_retry_loop())

        try:
            while self._running:
                try:
                    chunk = await asyncio.wait_for(reader.read(512), timeout=0.1)
                    if not chunk:
                        continue
                    decoder.feed(chunk)
                    for payload in decoder.frames():
                        try:
                            data = json.loads(payload.decode("utf-8"))
                            msg = message_from_dict(data)
                            if not msg.is_expired():
                                await self._handle_inbound(msg)
                            else:
                                logger.debug(
                                    "Discarded expired %s from %s",
                                    msg.msg_class, msg.source_id,
                                )
                        except json.JSONDecodeError as exc:
                            logger.warning("Bad JSON in frame: %s", exc)
                        except Exception as exc:
                            logger.warning("Frame parse error: %s", exc)
                except asyncio.TimeoutError:
                    continue   # normal — just no data this tick
                except asyncio.CancelledError:
                    break
                except Exception as exc:
                    logger.error("Serial RX error: %s", exc, exc_info=True)
        finally:
            ack_task.cancel()
            if self._writer:
                self._writer.close()
            logger.info("Serial transport adapter stopped")

    def stop(self) -> None:
        self._running = False

    # ------------------------------------------------------------------
    # Health / metrics API  (same shape as simulated adapter)
    # ------------------------------------------------------------------

    def get_node_health(self, node_id: str) -> Dict[str, Any]:
        node = self._nodes.get(node_id)
        return node.to_dict() if node else {}

    def get_all_node_health(self) -> Dict[str, Dict]:
        return {nid: node.to_dict() for nid, node in self._nodes.items()}
