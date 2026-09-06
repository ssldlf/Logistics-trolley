#!/usr/bin/env python3
"""无 ROS：报文 roundtrip、CRC、UDP 本机单播。"""
from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from packet import (  # noqa: E402
    PACKET_SIZE,
    FLAG_GYRO,
    FLAG_ODOM,
    FLAG_YAW,
    LeaderState,
    PacketError,
    pack_leader_state,
    unpack_leader_state,
)
from transport import UdpTransport  # noqa: E402


def _check(name: str, cond: bool, detail: str = "") -> None:
    if not cond:
        raise AssertionError(f"{name} 失败 {detail}")
    print(f"  OK  {name}")


def test_roundtrip() -> None:
    st = LeaderState(
        src_id=0,
        seq=42,
        t_ms=123456789,
        vx=0.35,
        omega_z=-0.12,
        yaw=2.5,
        flags=FLAG_ODOM | FLAG_GYRO | FLAG_YAW,
    )
    raw = pack_leader_state(st)
    _check("长度 32", len(raw) == PACKET_SIZE)
    got = unpack_leader_state(raw)
    _check("src/seq", got.src_id == 0 and got.seq == 42)
    _check("vx", abs(got.vx - 0.35) < 1e-6)
    _check("omega", abs(got.omega_z + 0.12) < 1e-6)
    _check("yaw wrap", abs(got.yaw - 2.5) < 1e-5)


def test_crc_and_reserved() -> None:
    raw = bytearray(
        pack_leader_state(
            LeaderState(src_id=0, seq=1, t_ms=1, vx=0.0, omega_z=0.0, yaw=0.0)
        )
    )
    raw[14] ^= 0xFF
    try:
        unpack_leader_state(bytes(raw))
        _check("CRC 应拒绝", False)
    except PacketError:
        _check("CRC 拒绝篡改", True)
    raw2 = bytearray(
        pack_leader_state(
            LeaderState(src_id=0, seq=1, t_ms=1, vx=0.0, omega_z=0.0, yaw=0.0)
        )
    )
    raw2[-1] = 1
    try:
        unpack_leader_state(bytes(raw2))
        _check("reserved 应拒绝", False)
    except PacketError:
        _check("reserved 非零拒绝", True)


def test_udp_unicast_loopback() -> None:
    rx = UdpTransport(bind="127.0.0.1", bind_port=25199, dests=[])
    tx = UdpTransport(bind="127.0.0.1", bind_port=0, dests=[("127.0.0.1", 25199)])
    got = []

    def _recv() -> None:
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            pkt = rx.recv(0.1)
            if pkt is not None:
                got.append(unpack_leader_state(pkt))
                return

    th = threading.Thread(target=_recv)
    th.start()
    time.sleep(0.05)
    st = LeaderState(src_id=0, seq=7, t_ms=9, vx=1.25, omega_z=0.5, yaw=-math.pi / 2)
    tx.send(pack_leader_state(st))
    th.join(timeout=2.5)
    tx.close()
    rx.close()
    _check("UDP 本机收到", len(got) == 1, f"n={len(got)}")
    _check("UDP vx", abs(got[0].vx - 1.25) < 1e-6)
    _check("UDP seq", got[0].seq == 7)


def main() -> None:
    print("=== leader_bridge packet ===")
    test_roundtrip()
    test_crc_and_reserved()
    test_udp_unicast_loopback()
    print("ALL PASS")


if __name__ == "__main__":
    main()
