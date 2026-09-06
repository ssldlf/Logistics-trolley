#!/usr/bin/env python3
"""本机串口读 LinkTrack，发布 /uwb/distance 给 relative_ekf。

UWB 测距在空口完成，不经 WiFi。115 和 117 各自读自己的模块。
"""
from __future__ import annotations

import glob
import json
import os
import sys
import time
from pathlib import Path
from typing import List, Optional

import rospy
from std_msgs.msg import Float32, String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from nlink import RangeFrame, StreamParser, pick_distance, unpack_range_frame  # noqa: E402

SKIP_PORTS = {"/dev/wheeltec_controller", "/dev/ttyTHS1", "/dev/ttyTHS2"}


def _list_serial_ports() -> List[str]:
    ports: List[str] = []
    for pat in (
        "/dev/serial/by-id/*",
        "/dev/ttyCH343USB*",
        "/dev/ttyUSB*",
        "/dev/ttyACM*",
    ):
        ports.extend(sorted(glob.glob(pat)))
    out: List[str] = []
    for p in ports:
        if p in SKIP_PORTS:
            continue
        if p not in out:
            out.append(p)
    return out


def _open_serial(port: str, baud: int):
    try:
        import serial
    except ImportError as exc:
        raise RuntimeError("需要 pyserial：pip3 install --user pyserial") from exc
    return serial.Serial(port=port, baudrate=int(baud), timeout=0.05)


def probe_nlink_port(port: str, baud: int, timeout: float = 2.0) -> bool:
    try:
        ser = _open_serial(port, baud)
    except Exception:
        return False
    try:
        parser = StreamParser()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = ser.read(256)
            if not chunk:
                continue
            for raw in parser.feed(chunk):
                try:
                    unpack_range_frame(raw)
                    return True
                except Exception:
                    continue
        return False
    finally:
        ser.close()


def resolve_port(explicit: str, baud: int) -> str:
    if explicit and explicit != "auto":
        return explicit
    cands = _list_serial_ports()
    if not cands:
        raise RuntimeError("没有串口。把 LinkTrack 插上后再开。")
    rospy.loginfo("探测 NLink 串口: %s", cands)
    for p in cands:
        if probe_nlink_port(p, baud, timeout=1.8):
            rospy.loginfo("选用 %s", p)
            return p
    rospy.logwarn("未探到 NLink 帧，回退第一个串口 %s", cands[0])
    return cands[0]


class UwbNode:
    def __init__(self) -> None:
        self.local_id = int(rospy.get_param("~local_id", 0))
        self.remote_id = int(rospy.get_param("~remote_id", 1))
        baud = int(rospy.get_param("~baud", 921600))
        port_arg = str(rospy.get_param("~port", "auto")).strip()
        self.min_r = float(rospy.get_param("~min_r", 0.15))
        self.max_r = float(rospy.get_param("~max_r", 50.0))
        self.port = resolve_port(port_arg, baud)
        self.ser = _open_serial(self.port, baud)
        self.parser = StreamParser()
        self.pub_d = rospy.Publisher(
            str(rospy.get_param("~distance_topic", "/uwb/distance")),
            Float32,
            queue_size=20,
        )
        self.pub_peers = rospy.Publisher(
            str(rospy.get_param("~peers_topic", "/uwb/peers")),
            String,
            queue_size=20,
        )
        self.pub_dbg = rospy.Publisher("/uwb/debug", String, queue_size=5)
        self._ok = 0
        self._drop = 0
        rospy.loginfo(
            "uwb_bridge port=%s baud=%s local_id=%s remote_id=%s master=%s ip=%s",
            self.port,
            baud,
            self.local_id,
            self.remote_id,
            os.environ.get("ROS_MASTER_URI", ""),
            os.environ.get("ROS_IP", ""),
        )

    def _publish(self, fr: RangeFrame) -> None:
        nodes = [
            {"id": int(n.node_id), "d": round(float(n.distance_m), 4)}
            for n in fr.nodes
            if self.min_r <= float(n.distance_m) <= self.max_r
        ]
        self.pub_peers.publish(
            String(
                data=json.dumps(
                    {
                        "local_id": int(fr.local_id),
                        "remote_id": self.remote_id,
                        "nodes": nodes,
                    },
                    ensure_ascii=False,
                )
            )
        )
        dist = pick_distance(fr, self.remote_id)
        if dist is None or dist < self.min_r or dist > self.max_r:
            self._drop += 1
            return
        self.pub_d.publish(Float32(data=float(dist)))
        self._ok += 1
        if self._ok % 10 == 1:
            self.pub_dbg.publish(
                String(
                    data=json.dumps(
                        {
                            "port": self.port,
                            "local_id": fr.local_id,
                            "remote_id": self.remote_id,
                            "distance_m": round(float(dist), 4),
                            "n_nodes": len(fr.nodes),
                            "nodes": nodes,
                            "ok": self._ok,
                            "drop": self._drop,
                            "volt": round(fr.voltage, 2),
                        },
                        ensure_ascii=False,
                    )
                )
            )

    def spin_once(self) -> None:
        chunk = self.ser.read(512)
        if not chunk:
            return
        for raw in self.parser.feed(chunk):
            try:
                fr = unpack_range_frame(raw)
            except Exception:
                self._drop += 1
                continue
            self._publish(fr)

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass


def main() -> None:
    rospy.init_node("uwb_bridge")
    node = UwbNode()
    rate = rospy.Rate(200)
    try:
        while not rospy.is_shutdown():
            node.spin_once()
            rate.sleep()
    finally:
        node.close()


if __name__ == "__main__":
    main()
