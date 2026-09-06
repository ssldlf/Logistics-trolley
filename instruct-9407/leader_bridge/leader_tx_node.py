#!/usr/bin/env python3
"""头机发送：订本车 /odom（可选 /imu），按定死短包发出。默认 UDP 单播。"""
from __future__ import annotations

import math
import os
import sys
import threading
from pathlib import Path

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from packet import FLAG_GYRO, FLAG_ODOM, FLAG_YAW, LeaderState, pack_leader_state  # noqa: E402
from transport import make_transport, parse_dests  # noqa: E402


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class LeaderTxNode:
    def __init__(self) -> None:
        self.src_id = int(rospy.get_param("~src_id", 0))
        self.rate_hz = float(rospy.get_param("~rate_hz", 20.0))
        kind = str(rospy.get_param("~transport", "udp"))
        dest_port = int(rospy.get_param("~dest_port", 25100))
        dest_spec = str(rospy.get_param("~dests", "10.1.1.117,10.1.1.118,10.1.1.119"))
        dests = parse_dests(dest_spec, dest_port)
        if kind.strip().lower() == "udp" and not dests:
            raise rospy.ROSException("UDP 发送目标为空，请设 ~dests")
        bind = str(rospy.get_param("~bind", "0.0.0.0"))
        bind_port = int(rospy.get_param("~bind_port", 0))
        self.tr = make_transport(
            kind,
            bind=bind,
            bind_port=bind_port,
            dests=dests,
            serial_port=str(rospy.get_param("~serial_port", "/dev/ttyUSB0")),
            serial_baud=int(rospy.get_param("~serial_baud", 9600)),
        )
        self._lock = threading.Lock()
        self._vx = 0.0
        self._omega = 0.0
        self._yaw = 0.0
        self._flags = 0
        self._seq = 0
        self._have_odom = False
        self.pub_dbg = rospy.Publisher("/leader_bridge/tx_debug", String, queue_size=5)
        self.odom_topic = str(rospy.get_param("~odom_topic", "/odom"))

        rospy.Subscriber(self.odom_topic, Odometry, self._odom_cb, queue_size=20)
        imu_topic = str(rospy.get_param("~imu_topic", "")).strip()
        if imu_topic:
            rospy.Subscriber(imu_topic, Imu, self._imu_cb, queue_size=50)
            rospy.loginfo("头机桥订 IMU %s", imu_topic)

        period = 1.0 / max(1.0, self.rate_hz)
        rospy.Timer(rospy.Duration(period), self._tick)
        rospy.loginfo(
            "leader_tx src=%s rate=%.1f Hz transport=%s dests=%s odom=%s master=%s ip=%s",
            self.src_id,
            self.rate_hz,
            kind,
            dests if kind.strip().lower() == "udp" else rospy.get_param("~serial_port"),
            self.odom_topic,
            os.environ.get("ROS_MASTER_URI", ""),
            os.environ.get("ROS_IP", ""),
        )

    def _odom_cb(self, msg: Odometry) -> None:
        with self._lock:
            self._vx = float(msg.twist.twist.linear.x)
            w = float(msg.twist.twist.angular.z)
            if abs(w) > 1e-6 or not (self._flags & FLAG_GYRO):
                self._omega = w
            self._yaw = _yaw_from_quat(msg.pose.pose.orientation)
            self._flags |= FLAG_ODOM | FLAG_YAW
            if abs(w) > 1e-6:
                self._flags |= FLAG_GYRO
            self._have_odom = True

    def _imu_cb(self, msg: Imu) -> None:
        with self._lock:
            self._omega = float(msg.angular_velocity.z)
            self._flags |= FLAG_GYRO

    def _tick(self, _evt) -> None:
        with self._lock:
            if not self._have_odom:
                rospy.logwarn_throttle(
                    5.0, "leader_tx 还没有收到 %s，先开底盘 launch", self.odom_topic
                )
                return
            st = LeaderState(
                src_id=self.src_id,
                seq=self._seq,
                t_ms=int((rospy.Time.now().to_sec() * 1000.0) % 4294967296),
                vx=self._vx,
                omega_z=self._omega,
                yaw=self._yaw,
                flags=self._flags,
            )
            self._seq = (self._seq + 1) & 0xFFFF
        payload = pack_leader_state(st)
        try:
            self.tr.send(payload)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "leader_tx send 失败: %s", exc)
            return
        if st.seq % int(max(1.0, self.rate_hz)) == 0:
            self.pub_dbg.publish(
                String(
                    data=(
                        f"seq={st.seq} vx={st.vx:.3f} wz={st.omega_z:.3f} "
                        f"yaw={st.yaw:.3f} flags={st.flags}"
                    )
                )
            )


def main() -> None:
    rospy.init_node("leader_tx")
    node = LeaderTxNode()
    try:
        rospy.spin()
    finally:
        node.tr.close()


if __name__ == "__main__":
    main()
