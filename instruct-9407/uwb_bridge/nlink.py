#!/usr/bin/env python3
"""Nooploop NLink 解析（手册 V1.4）。

车车测距主用 NodeFrame2（0x55 0x04，DR 分布式测距）。
若 NAssistant 配成 LP 标签，则解析 TagFrame0（0x55 0x01）的 dis0..dis7。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

HEADER = 0x55
MARK_TAG_FRAME0 = 0x01
MARK_NODE_FRAME0 = 0x02
MARK_NODE_FRAME2 = 0x04

NODEFRAME2_FIXED = 119  # 官方 nlink_unpack.fixed_part_size
NODEFRAME2_NODE = 13
TAGFRAME0_SIZE = 128

MULTIPLY_DIS = 1000.0
MULTIPLY_RSSI = 2.0
MULTIPLY_VOLTAGE = 1000.0


class NlinkError(ValueError):
    pass


@dataclass
class RemoteNode:
    role: int
    node_id: int
    distance_m: float
    fp_rssi: float = 0.0
    rx_rssi: float = 0.0


@dataclass
class RangeFrame:
    mark: int
    local_id: int
    local_role: int
    voltage: float
    nodes: List[RemoteNode] = field(default_factory=list)
    system_time_ms: int = 0


def checksum_ok(raw: bytes) -> bool:
    if len(raw) < 2:
        return False
    return (sum(raw[:-1]) & 0xFF) == raw[-1]


def frame_length(raw: bytes) -> Optional[int]:
    """变长帧：offset 2 的 uint16 是整帧长度（含头和校验）。定长 TagFrame0 为 128。"""
    if len(raw) < 2 or raw[0] != HEADER:
        return None
    mark = raw[1]
    if mark == MARK_TAG_FRAME0:
        return TAGFRAME0_SIZE
    if len(raw) < 4:
        return None
    n = raw[2] | (raw[3] << 8)
    if n < 5 or n > 4096:
        return None
    return n


def unpack_int24(b: bytes) -> int:
    v = b[0] | (b[1] << 8) | (b[2] << 16)
    if v & 0x800000:
        v -= 0x1000000
    return v


def pack_int24(v: int) -> bytes:
    v &= 0xFFFFFF
    return bytes((v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF))


def _dis_m(raw24: bytes) -> float:
    return unpack_int24(raw24) / MULTIPLY_DIS


def unpack_nodeframe2(raw: bytes) -> RangeFrame:
    if len(raw) < NODEFRAME2_FIXED + 1:
        raise NlinkError("nodeframe2 too short")
    if raw[0] != HEADER or raw[1] != MARK_NODE_FRAME2:
        raise NlinkError("not nodeframe2")
    n = frame_length(raw)
    if n is None or len(raw) < n:
        raise NlinkError("truncated")
    if not checksum_ok(raw[:n]):
        raise NlinkError("bad checksum")
    count = raw[118]
    need = NODEFRAME2_FIXED + count * NODEFRAME2_NODE + 1
    if n < need:
        raise NlinkError(f"length {n} < {need}")
    nodes: List[RemoteNode] = []
    off = NODEFRAME2_FIXED
    for _ in range(count):
        blk = raw[off : off + NODEFRAME2_NODE]
        nodes.append(
            RemoteNode(
                role=blk[0],
                node_id=blk[1],
                distance_m=_dis_m(blk[2:5]),
                fp_rssi=blk[5] / MULTIPLY_RSSI,
                rx_rssi=blk[6] / MULTIPLY_RSSI,
            )
        )
        off += NODEFRAME2_NODE
    volt = (raw[116] | (raw[117] << 8)) / MULTIPLY_VOLTAGE
    t_ms = raw[6] | (raw[7] << 8) | (raw[8] << 16) | (raw[9] << 24)
    return RangeFrame(
        mark=MARK_NODE_FRAME2,
        local_id=raw[5],
        local_role=raw[4],
        voltage=volt,
        nodes=nodes,
        system_time_ms=t_ms,
    )


def unpack_tagframe0(raw: bytes) -> RangeFrame:
    if len(raw) < TAGFRAME0_SIZE:
        raise NlinkError("tagframe0 too short")
    if raw[0] != HEADER or raw[1] != MARK_TAG_FRAME0:
        raise NlinkError("not tagframe0")
    if not checksum_ok(raw[:TAGFRAME0_SIZE]):
        raise NlinkError("bad checksum")
    nodes: List[RemoteNode] = []
    off = 22
    for aid in range(8):
        d = _dis_m(raw[off : off + 3])
        off += 3
        if d <= 0.001:
            continue
        nodes.append(RemoteNode(role=1, node_id=aid, distance_m=d))
    volt = (raw[120] | (raw[121] << 8)) / MULTIPLY_VOLTAGE
    return RangeFrame(
        mark=MARK_TAG_FRAME0,
        local_id=raw[2],
        local_role=raw[3],
        voltage=volt,
        nodes=nodes,
    )


def unpack_range_frame(raw: bytes) -> RangeFrame:
    if len(raw) < 2 or raw[0] != HEADER:
        raise NlinkError("bad header")
    mark = raw[1]
    if mark == MARK_NODE_FRAME2:
        return unpack_nodeframe2(raw)
    if mark == MARK_TAG_FRAME0:
        return unpack_tagframe0(raw)
    raise NlinkError(f"unsupported mark 0x{mark:02x}")


def pick_distance(frame: RangeFrame, remote_id: int) -> Optional[float]:
    """remote_id < 0：取第一个有效距离。"""
    if remote_id < 0:
        return frame.nodes[0].distance_m if frame.nodes else None
    for n in frame.nodes:
        if n.node_id == remote_id:
            return n.distance_m
    return None


def pack_nodeframe2(
    local_id: int,
    nodes: List[Tuple[int, float]],
    *,
    local_role: int = 0,
    voltage: float = 5.0,
) -> bytes:
    """测试用：组一帧合法 NodeFrame2。"""
    count = len(nodes)
    n = NODEFRAME2_FIXED + count * NODEFRAME2_NODE + 1
    buf = bytearray(n)
    buf[0] = HEADER
    buf[1] = MARK_NODE_FRAME2
    buf[2] = n & 0xFF
    buf[3] = (n >> 8) & 0xFF
    buf[4] = local_role & 0xFF
    buf[5] = local_id & 0xFF
    mv = int(round(voltage * MULTIPLY_VOLTAGE)) & 0xFFFF
    buf[116] = mv & 0xFF
    buf[117] = (mv >> 8) & 0xFF
    buf[118] = count
    off = NODEFRAME2_FIXED
    for nid, dist in nodes:
        buf[off] = 0
        buf[off + 1] = nid & 0xFF
        buf[off + 2 : off + 5] = pack_int24(int(round(dist * MULTIPLY_DIS)))
        buf[off + 5] = 80
        buf[off + 6] = 70
        off += NODEFRAME2_NODE
    buf[-1] = sum(buf[:-1]) & 0xFF
    return bytes(buf)


class StreamParser:
    """从串口字节流切出完整 NLink 帧。"""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> List[bytes]:
        self._buf.extend(chunk)
        out: List[bytes] = []
        while True:
            raw = self._pop()
            if raw is None:
                break
            out.append(raw)
        return out

    def _pop(self) -> Optional[bytes]:
        buf = self._buf
        while True:
            idx = buf.find(bytes((HEADER,)))
            if idx < 0:
                buf.clear()
                return None
            if idx:
                del buf[:idx]
            if len(buf) < 2:
                return None
            if buf[1] not in {MARK_TAG_FRAME0, MARK_NODE_FRAME2}:
                del buf[0]
                continue
            n = TAGFRAME0_SIZE if buf[1] == MARK_TAG_FRAME0 else frame_length(bytes(buf[: min(4, len(buf))]))
            if n is None:
                if len(buf) < 4:
                    return None
                del buf[0]
                continue
            if n < 5:
                del buf[0]
                continue
            if len(buf) < n:
                return None
            raw = bytes(buf[:n])
            if checksum_ok(raw):
                del buf[:n]
                return raw
            del buf[0]
