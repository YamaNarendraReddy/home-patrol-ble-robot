"""Lightweight MQTT 3.1.1 client with zero external dependencies."""

import socket
import struct
from typing import Optional


def _encode_remaining_length(length: int) -> bytes:
    out = bytearray()
    while True:
        byte = length % 128
        length //= 128
        if length > 0:
            byte |= 0x80
        out.append(byte)
        if length == 0:
            break
    return bytes(out)


def _encode_utf8(text: str) -> bytes:
    raw = text.encode("utf-8")
    return struct.pack(">H", len(raw)) + raw


def build_connect_packet(client_id: str, keepalive_s: int = 30) -> bytes:
    var_header = _encode_utf8("MQTT") + bytes([4, 0x02]) + struct.pack(">H", keepalive_s)
    payload = _encode_utf8(client_id)
    remaining = var_header + payload
    return bytes([0x10]) + _encode_remaining_length(len(remaining)) + remaining


def build_publish_packet(topic: str, message: bytes, retain: bool = False) -> bytes:
    flags = 0x31 if retain else 0x30  # QoS 0
    var_header = _encode_utf8(topic)
    remaining = var_header + message
    return bytes([flags]) + _encode_remaining_length(len(remaining)) + remaining


class SimpleMqttPublisher:
    """Publishes MQTT 3.1.1 QoS-0 messages over TCP with non-fatal reconnect."""

    def __init__(self, host: str = "127.0.0.1", port: int = 1883, client_id: str = "patrol_robot"):
        self.host = host
        self.port = port
        self.client_id = client_id
        self._sock: Optional[socket.socket] = None

    def connect(self, timeout_s: float = 1.0) -> bool:
        self.close()
        try:
            sock = socket.create_connection((self.host, self.port), timeout=timeout_s)
            sock.sendall(build_connect_packet(self.client_id))
            connack = sock.recv(4)
            if len(connack) >= 4 and connack[0] == 0x20 and connack[3] == 0x00:
                sock.settimeout(2.0)  # never block forever on a dead broker
                self._sock = sock
                return True
            sock.close()
        except OSError:
            pass
        return False

    def publish(self, topic: str, payload: str, retain: bool = False) -> bool:
        if self._sock is None and not self.connect(timeout_s=0.3):
            return False
        assert self._sock is not None
        try:
            pkt = build_publish_packet(topic, payload.encode("utf-8"), retain=retain)
            self._sock.sendall(pkt)
            return True
        except OSError:
            self.close()
            return False

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.sendall(b"\xe0\x00")
            except OSError:
                pass
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None
