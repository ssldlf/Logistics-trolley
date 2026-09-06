#!/usr/bin/env python3
"""传输后端。UDP 联调；serial 留给 470 MHz/LoRa 透明数传。报文仍是 packet.py 的 32 字节。"""
from __future__ import annotations

import socket
from typing import Iterable, List, Optional, Sequence, Tuple

from packet import MAGIC, PACKET_SIZE

Addr = Tuple[str, int]


class Transport:
    def send(self, payload: bytes) -> None:
        raise NotImplementedError

    def recv(self, timeout: float) -> Optional[bytes]:
        """超时返回 None；收到则返回恰好 PACKET_SIZE 的 payload。"""
        raise NotImplementedError

    def close(self) -> None:
        pass


class UdpTransport(Transport):
    """UDP 单播：一份 payload 发到 dests 里每一个 (ip, port)。"""

    def __init__(
        self,
        bind: str = "0.0.0.0",
        bind_port: int = 0,
        dests: Optional[Sequence[Addr]] = None,
    ) -> None:
        self.dests: List[Addr] = list(dests or [])
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((bind, int(bind_port)))

    def send(self, payload: bytes) -> None:
        if len(payload) != PACKET_SIZE:
            raise ValueError(f"payload size {len(payload)} != {PACKET_SIZE}")
        for ip, port in self.dests:
            self._sock.sendto(payload, (ip, int(port)))

    def recv(self, timeout: float) -> Optional[bytes]:
        self._sock.settimeout(max(0.0, float(timeout)))
        try:
            data, _addr = self._sock.recvfrom(256)
        except socket.timeout:
            return None
        except OSError:
            return None
        if len(data) != PACKET_SIZE:
            return None
        return data

    def close(self) -> None:
        try:
            self._sock.close()
        except OSError:
            pass


class SerialTransport(Transport):
    """透明数传 / LoRa：UART 流里搜 MAGIC 再读满 32 字节。需要 pyserial。"""

    def __init__(self, port: str, baud: int = 9600) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("serial 传输需要 pyserial：pip3 install pyserial") from exc
        self._ser = serial.Serial(port=port, baudrate=int(baud), timeout=0.05)
        self._buf = bytearray()

    def send(self, payload: bytes) -> None:
        if len(payload) != PACKET_SIZE:
            raise ValueError(f"payload size {len(payload)} != {PACKET_SIZE}")
        self._ser.write(payload)
        self._ser.flush()

    def recv(self, timeout: float) -> Optional[bytes]:
        import time

        deadline = time.monotonic() + max(0.0, float(timeout))
        while time.monotonic() < deadline:
            chunk = self._ser.read(64)
            if chunk:
                self._buf.extend(chunk)
            pkt = self._pop_packet()
            if pkt is not None:
                return pkt
            time.sleep(0.005)
        return self._pop_packet()

    def _pop_packet(self) -> Optional[bytes]:
        while True:
            idx = self._buf.find(MAGIC)
            if idx < 0:
                if len(self._buf) >= 4:
                    self._buf = self._buf[-3:]
                return None
            if idx:
                del self._buf[:idx]
            if len(self._buf) < PACKET_SIZE:
                return None
            pkt = bytes(self._buf[:PACKET_SIZE])
            del self._buf[:PACKET_SIZE]
            return pkt

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass


def parse_dests(spec: str, port: int) -> List[Addr]:
    dests: List[Addr] = []
    for item in spec.split(","):
        item = item.strip()
        if not item:
            continue
        if ":" in item:
            ip, p = item.rsplit(":", 1)
            dests.append((ip.strip(), int(p)))
        else:
            dests.append((item, int(port)))
    return dests


def make_transport(
    kind: str,
    *,
    bind: str = "0.0.0.0",
    bind_port: int = 0,
    dests: Optional[Iterable[Addr]] = None,
    serial_port: str = "/dev/ttyUSB0",
    serial_baud: int = 9600,
) -> Transport:
    kind = (kind or "udp").strip().lower()
    if kind == "udp":
        return UdpTransport(bind=bind, bind_port=bind_port, dests=list(dests or []))
    if kind in {"serial", "lora", "radio"}:
        return SerialTransport(serial_port, serial_baud)
    raise ValueError(f"unknown transport {kind!r} (udp|serial)")
