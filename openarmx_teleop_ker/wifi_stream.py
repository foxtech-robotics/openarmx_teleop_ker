"""UDP/Wi-Fi transport for the OpenArm KER self-describing stream.

The KER sends each sensor snapshot as one UDP datagram.  Teleoperation only
uses the newest pose, so a lost datagram is discarded instead of being queued
or retransmitted like TCP data.  The same UDP socket carries low-rate command
frames and a heartbeat lease used by the firmware to detect an abandoned PC.
"""

from __future__ import annotations

import socket
import struct
import threading
import time
from typing import Any

HEADER_STREAM = b"\xa5\x5a"
HEADER_PING = b"\xa5\x50"
CMD_PING = b"\x00"
CMD_STANDBY = b"\x01"
CMD_STREAM = b"\x02"
CMD_HEARTBEAT = b"\x05"

# Must match WiFiStream.cpp.  One heartbeat per second gives weak Wi-Fi plenty
# of margin before the M5's 30-second session lease expires.
HEARTBEAT_PERIOD_S = 1.0
HEARTBEAT_TIMEOUT_S = 30.0
# If the M5 has rebooted, changed Wi-Fi AP, or its lease expired, heartbeats
# alone cannot establish a session.  Re-run the existing PING/schema/START
# sequence after this much received-data silence; ordinary packet loss never
# causes a restart because the M5 allows 30 seconds without a heartbeat.
REHANDSHAKE_AFTER_S = 5.0
TYPE_MAP = {0: "I", 1: "H", 2: "B", 3: "i", 4: "h", 5: "f", 6: "?"}


class WiFiKERStream:
    """Read latest KER UDP snapshots and maintain the firmware session lease."""

    def __init__(self, host: str = "openarm-ker.local", port: int = 19090,
                 connect_timeout: float = 3.0, socket_timeout: float = 0.02) -> None:
        self.host = host
        self.port = port
        self.connect_timeout = connect_timeout
        self.socket_timeout = socket_timeout
        self.metadata: dict[str, str] = {}
        self._socket: socket.socket | None = None
        self._fields: list[tuple[str, int]] = []
        self._format = ""
        self._packet_size = 0
        self._latest_data: dict[str, Any] | None = None
        self._data_lock = threading.Lock()
        self.packets_received = 0
        self.checksum_errors = 0
        self.socket_timeouts = 0
        self.last_packet_monotonic: float | None = None
        self.last_error: str | None = None
        self._last_rehandshake_monotonic = 0.0
        self._running = False
        self._thread: threading.Thread | None = None

    @property
    def endpoint(self) -> str:
        return f"udp://{self.host}:{self.port}"

    @property
    def is_connected(self) -> bool:
        return self._running

    def connect(self) -> None:
        # connect() fixes the peer address but remains UDP: it performs no
        # transport handshake and does not make delivery reliable.
        resolved = socket.getaddrinfo(self.host, self.port, socket.AF_INET,
                                      socket.SOCK_DGRAM)[0][4]
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.settimeout(self.socket_timeout)
        self._socket.connect(resolved)
        self._fetch_schema()
        self._running = True
        self._thread = threading.Thread(target=self._read_loop,
                                        name="ker-wifi-udp-reader", daemon=True)
        self._thread.start()

    def _fetch_schema(self) -> None:
        deadline = time.monotonic() + self.connect_timeout
        next_ping = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_ping:
                self.send_command(CMD_PING)
                next_ping = now + 0.5
            packet = self._read_raw(1024)
            if packet.startswith(HEADER_PING) and self._parse_schema(packet):
                return
        raise TimeoutError(f"Timed out waiting for KER UDP schema from {self.endpoint}")

    def _parse_schema(self, packet: bytes) -> bool:
        if len(packet) < 47:
            return False
        pos = 2
        fw = packet[pos:pos + 16].decode("utf-8", "ignore").rstrip("\0")
        pos += 16
        hw = packet[pos:pos + 16].decode("utf-8", "ignore").rstrip("\0")
        pos += 16
        updated = packet[pos:pos + 12].decode("utf-8", "ignore").rstrip("\0")
        pos += 12
        count = packet[pos]
        pos += 1
        if len(packet) < pos + count * 18:
            return False
        fields: list[tuple[str, int]] = []
        fmt = "<"
        for _ in range(count):
            key = packet[pos:pos + 16].decode("utf-8", "ignore").rstrip("\0")
            type_id, item_count = packet[pos + 16], packet[pos + 17]
            pos += 18
            if type_id not in TYPE_MAP:
                raise RuntimeError(f"Unsupported KER schema type {type_id}")
            fields.append((key, item_count))
            fmt += (str(item_count) if item_count > 1 else "") + TYPE_MAP[type_id]
        self.metadata = {"fw": fw, "hw": hw, "updated": updated}
        self._fields, self._format = fields, fmt
        self._packet_size = 2 + struct.calcsize(fmt) + 1
        return True

    def _read_loop(self) -> None:
        next_heartbeat = time.monotonic() + HEARTBEAT_PERIOD_S
        while self._running:
            try:
                now = time.monotonic()
                if now >= next_heartbeat:
                    self.send_command(CMD_HEARTBEAT)
                    next_heartbeat = now + HEARTBEAT_PERIOD_S
                packet = self._read_raw(512)
                if packet:
                    if packet.startswith(HEADER_PING) and self._parse_schema(packet):
                        self.send_command(CMD_STREAM)
                    else:
                        self._accept_stream_packet(packet)

                # UDP has no connection notification.  Ask the M5 to create
                # a fresh lease and resume STREAM after a sustained outage.
                # This is intentionally much shorter than the M5's 30-second
                # lease only for recovery after device/AP reset; it does not
                # declare the robot safe or discard the M5 session itself.
                if (self.last_packet_monotonic is not None
                        and now - self.last_packet_monotonic > REHANDSHAKE_AFTER_S
                        and now - self._last_rehandshake_monotonic > REHANDSHAKE_AFTER_S):
                    self.send_command(CMD_PING)
                    self._last_rehandshake_monotonic = now
            except Exception as exc:
                self.last_error = str(exc)
                self._running = False

    def _accept_stream_packet(self, packet: bytes) -> None:
        if not packet.startswith(HEADER_STREAM) or len(packet) != self._packet_size:
            return
        checksum = 0
        for byte in packet[2:-1]:
            checksum ^= byte
        if checksum != packet[-1]:
            self.checksum_errors += 1
            return
        unpacked = struct.unpack(self._format, packet[2:-1])
        data: dict[str, Any] = {}
        value_index = 0
        for key, count in self._fields:
            data[key] = (unpacked[value_index] if count == 1
                         else list(unpacked[value_index:value_index + count]))
            value_index += count
        with self._data_lock:
            previous = self._latest_data
            # UDP can very occasionally reorder datagrams.  The M5 timestamp
            # is a wrapping uint32 microsecond clock; modulo comparison keeps
            # an older pose from replacing the latest usable one.
            if previous is not None and "timestamp" in previous and "timestamp" in data:
                delta = (int(data["timestamp"]) - int(previous["timestamp"])) & 0xFFFFFFFF
                if delta == 0 or delta >= 0x80000000:
                    return
            self._latest_data = data
            self.packets_received += 1
            self.last_packet_monotonic = time.monotonic()

    def _read_raw(self, size: int) -> bytes:
        if self._socket is None:
            return b""
        try:
            return self._socket.recv(size)
        except socket.timeout:
            self.socket_timeouts += 1
            return b""

    def recv(self) -> dict[str, Any] | None:
        with self._data_lock:
            packet = self._latest_data
            self._latest_data = None
        return packet

    def diagnostics(self) -> dict[str, Any]:
        with self._data_lock:
            last_packet = self.last_packet_monotonic
        age_ms = None if last_packet is None else max(
            0.0, (time.monotonic() - last_packet) * 1000.0)
        return {
            "endpoint": self.endpoint,
            "packets_received": self.packets_received,
            "checksum_errors": self.checksum_errors,
            "socket_timeouts": self.socket_timeouts,
            "last_packet_age_ms": age_ms,
            "last_error": self.last_error,
        }

    @staticmethod
    def _encode_command(command: bytes) -> bytes:
        if not command or len(command) > 3:
            raise ValueError("KER Wi-Fi command must contain 1 to 3 bytes")
        payload = command + bytes(3 - len(command))
        return b"\xa5\x43" + payload + bytes([payload[0] ^ payload[1] ^ payload[2]])

    def send_command(self, command: bytes) -> None:
        if self._socket is None:
            raise RuntimeError("KER UDP socket is not connected")
        self._socket.send(self._encode_command(command))

    def close(self) -> None:
        if self._running:
            try:
                self.send_command(CMD_STANDBY)
            except OSError:
                pass
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._socket is not None:
            self._socket.close()
            self._socket = None
