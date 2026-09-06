#!/usr/bin/env python3
"""无 ROS：NodeFrame2 打包/解包、流式切帧。"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from nlink import (  # noqa: E402
    StreamParser,
    pack_nodeframe2,
    pick_distance,
    unpack_nodeframe2,
)


def _check(name: str, cond: bool, detail: str = "") -> None:
    if not cond:
        raise AssertionError(f"{name} 失败 {detail}")
    print(f"  OK  {name}")


def test_roundtrip() -> None:
    raw = pack_nodeframe2(local_id=1, nodes=[(0, 1.250), (2, 3.0)])
    fr = unpack_nodeframe2(raw)
    _check("local_id", fr.local_id == 1)
    _check("n nodes", len(fr.nodes) == 2)
    _check("dis0", abs(fr.nodes[0].distance_m - 1.250) < 1e-3)
    _check("pick remote 0", abs((pick_distance(fr, 0) or 0) - 1.250) < 1e-3)
    _check("pick missing", pick_distance(fr, 9) is None)


def test_stream() -> None:
    a = pack_nodeframe2(0, [(1, 0.80)])
    b = pack_nodeframe2(0, [(1, 1.10)])
    junk = b"\x00\x55\x99" + a + b"xx" + b
    p = StreamParser()
    frames = p.feed(junk[:10]) + p.feed(junk[10:])
    dists = [unpack_nodeframe2(f).nodes[0].distance_m for f in frames]
    _check("切出 2 帧", len(frames) == 2, f"n={len(frames)}")
    _check("第一帧 0.80", abs(dists[0] - 0.80) < 1e-3)
    _check("第二帧 1.10", abs(dists[1] - 1.10) < 1e-3)


def main() -> None:
    print("=== uwb_bridge nlink ===")
    test_roundtrip()
    test_stream()
    print("ALL PASS")


if __name__ == "__main__":
    main()
