#!/usr/bin/env python3
"""定死的车车短包。UDP 与 470 MHz/LoRa 共用，换传输层不改此文件。

32 字节小端：

  0  4  magic     b'LC01'
  4  1  version   1
  5  1  src_id    0=carA 1=carB 2=carC
  6  1  msg_type  1=LEADER_STATE
  7  1  flags     bit0 odom  bit1 gyro  bit2 yaw
  8  2  seq       uint16
 10  4  t_ms      uint32 毫秒时间戳（截断）
 14  4  vx        float32  车体前向 m/s
 18  4  omega_z   float32  偏航角速度 rad/s
 22  4  yaw       float32  偏航 rad
 26  2  crc16     CCITT-FALSE，覆盖 0..25
 28  4  reserved  必须为 0；以后加字段请升 version
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

MAGIC = b"LC01"
VERSION = 1
MSG_LEADER_STATE = 1
PACKET_SIZE = 32

SRC_CAR_A = 0
SRC_CAR_B = 1
SRC_CAR_C = 2

FLAG_ODOM = 1 << 0
FLAG_GYRO = 1 << 1
FLAG_YAW = 1 << 2

# magic ver src type flags seq t_ms vx wz yaw crc reserved
_FMT = "<4sBBBBHI3fH4s"
assert struct.calcsize(_FMT) == PACKET_SIZE

_CRC_BODY = 26  # bytes covered by CRC


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def wrap_angle(yaw: float) -> float:
    return math.atan2(math.sin(yaw), math.cos(yaw))


@dataclass
class LeaderState:
    src_id: int
    seq: int
    t_ms: int
    vx: float
    omega_z: float
    yaw: float
    flags: int = FLAG_ODOM | FLAG_GYRO | FLAG_YAW
    msg_type: int = MSG_LEADER_STATE
    version: int = VERSION


class PacketError(ValueError):
    pass


def pack_leader_state(st: LeaderState) -> bytes:
    if st.version != VERSION:
        raise PacketError(f"unsupported version {st.version}")
    if st.msg_type != MSG_LEADER_STATE:
        raise PacketError(f"unsupported msg_type {st.msg_type}")
    body = struct.pack(
        "<4sBBBBHI3f",
        MAGIC,
        VERSION,
        int(st.src_id) & 0xFF,
        MSG_LEADER_STATE,
        int(st.flags) & 0xFF,
        int(st.seq) & 0xFFFF,
        int(st.t_ms) & 0xFFFFFFFF,
        float(st.vx),
        float(st.omega_z),
        wrap_angle(float(st.yaw)),
    )
    assert len(body) == _CRC_BODY
    crc = crc16_ccitt(body)
    return body + struct.pack("<H4s", crc, b"\x00\x00\x00\x00")


def unpack_leader_state(raw: bytes) -> LeaderState:
    if len(raw) != PACKET_SIZE:
        raise PacketError(f"size {len(raw)} != {PACKET_SIZE}")
    magic, ver, src, msg_type, flags, seq, t_ms, vx, wz, yaw, crc, reserved = struct.unpack(
        _FMT, raw
    )
    if magic != MAGIC:
        raise PacketError("bad magic")
    if ver != VERSION:
        raise PacketError(f"bad version {ver}")
    if msg_type != MSG_LEADER_STATE:
        raise PacketError(f"bad msg_type {msg_type}")
    if reserved != b"\x00\x00\x00\x00":
        raise PacketError("reserved must be zero")
    got = crc16_ccitt(raw[:_CRC_BODY])
    if got != crc:
        raise PacketError(f"crc mismatch got=0x{got:04x} exp=0x{crc:04x}")
    return LeaderState(
        src_id=src,
        seq=seq,
        t_ms=t_ms,
        vx=vx,
        omega_z=wz,
        yaw=yaw,
        flags=flags,
        msg_type=msg_type,
        version=ver,
    )
