"""
FxUAV P900 Serial Wire Framing

Wraps JSON message payloads in a lightweight frame so the GCS can recover
clean message boundaries from the raw serial byte stream that the P900 delivers.

Frame layout (5 bytes overhead + payload):
  ┌────────┬────────┬────────────┬─────────────┬──────────┐
  │ 0xFA   │ 0xAA   │ LEN_HI     │ LEN_LO      │ PAYLOAD… │ … CHECKSUM │
  │ magic0 │ magic1 │ uint16 BE  │ (N bytes)   │ XOR byte │
  └────────┴────────┴────────────┴─────────────┴──────────┘

  MAGIC     : 2 bytes, 0xFA 0xAA
  LENGTH    : 2 bytes big-endian unsigned, byte count of PAYLOAD
  PAYLOAD   : UTF-8 JSON of message.to_dict()
  CHECKSUM  : 1 byte, XOR of every byte in PAYLOAD

The P900 radio itself has hardware CRC/FEC; the checksum here is a
lightweight sanity check for reassembly errors or serial glitches.
Corrupted frames are silently discarded — the ACK/retry layer handles
recovery of important messages.
"""

import struct

MAGIC = b'\xfa\xaa'
_HEADER = 4   # 2 magic + 2 length
_OVERHEAD = 5  # header + 1 checksum


def encode(payload: bytes) -> bytes:
    """Return a complete wire frame wrapping *payload*."""
    length = len(payload)
    checksum = 0
    for b in payload:
        checksum ^= b
    return MAGIC + struct.pack(">H", length) + payload + bytes([checksum])


def _xor(data: bytes) -> int:
    result = 0
    for b in data:
        result ^= b
    return result


class FrameDecoder:
    """
    Stateful incremental frame decoder.

    Usage:
        decoder = FrameDecoder()
        decoder.feed(chunk)          # bytes received from serial port
        for payload in decoder.frames():
            msg = json.loads(payload)
            ...

    The decoder handles split reads and garbage bytes before the first
    valid magic. Corrupt frames (bad checksum) are dropped silently.
    """

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> None:
        """Append newly received bytes to the internal buffer."""
        self._buf.extend(data)

    def frames(self):
        """
        Yield each validated payload bytes object found in the buffer.
        Advances the buffer past consumed bytes (valid or garbage).
        """
        while True:
            # Locate magic
            idx = self._buf.find(MAGIC)
            if idx == -1:
                # No magic anywhere — keep only the last byte in case it's
                # the start of a split magic sequence arriving next read.
                self._buf = self._buf[-1:] if self._buf else bytearray()
                return

            if idx > 0:
                # Garbage before magic — discard it
                del self._buf[:idx]

            # Need at least header bytes + 1 checksum to know frame size
            if len(self._buf) < _HEADER + 1:
                return  # wait for more data

            length = struct.unpack(">H", bytes(self._buf[2:4]))[0]
            frame_size = _HEADER + length + 1  # header + payload + checksum

            if len(self._buf) < frame_size:
                return  # incomplete frame — wait for more data

            payload = bytes(self._buf[_HEADER: _HEADER + length])
            checksum = self._buf[_HEADER + length]

            # Always consume the frame bytes regardless of checksum result
            del self._buf[:frame_size]

            if _xor(payload) == checksum:
                yield payload
            # else: bad checksum — silently drop, P900 HW CRC is authoritative
