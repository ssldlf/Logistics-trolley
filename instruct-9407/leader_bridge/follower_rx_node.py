#!/usr/bin/env python3
"""从机接收：把短包映成 /leader/odom 与 /leader/imu，relative_ekf 不用改订阅。"""
from __future__ import annotations

import math
import sys
import threading
from pathlib import Path

import rospy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from packet import FLAG_GYRO, FLAG_ODOM, PacketError, unpack_leader_state  # noqa: E402
from transport import make_transport  # noqa: E402


def _quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.z = math.sin(yaw * 0.5)
    return q


class FollowerRxNode:
    def __init__(self) -> None:
        self.accept_src = int(rospy.get_param("~accept_src", 0))
        kind = str(rospy.get_param("~transport", "udp"))
        bind = str(rospy.get_param("~bind", "0.0.0.0"))
        bind_port = int(rospy.get_param("~bind_port", 25100))
        self.tr = make_transport(
            kind,
            bind=bind,
            bind_port=bind_port,
            dests=[],
            serial_port=str(rospy.get_param("~serial_port", "/dev/ttyUSB0")),
            serial_baud=int(rospy.get_param("~serial_baud", 9600)),
        )
        self.frame_id = str(rospy.get_param("~frame_id", "leader_base"))
        self.pub_odom = rospy.Publisher(
            str(rospy.get_param("~leader_odom_topic", "/leader/odom")),
            Odometry,
            queue_size=20,
        )
        self.pub_imu = rospy.Publisher(
            str(rospy.get_param("~leader_imu_topic", "/leader/imu")),
            Imu,
            queue_size=20,
        )
        self.pub_dbg = rospy.Publisher("/leader_bridge/rx_debug", String, queue_size=5)
        self._px = 0.0
        self._py = 0.0
        self._last_t_ms = None
        self._ok = 0
        self._drop = 0
        self._stop = False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        rospy.loginfo(
            "follower_rx transport=%s bind=%s:%s accept_src=%s",
            kind,
            bind,
            bind_port if kind == "udp" else rospy.get_param("~serial_port"),
            self.accept_src,
        )

    def _loop(self) -> None:
        while not self._stop and not rospy.is_shutdown():
            raw = self.tr.recv(0.2)
            if raw is None:
                continue
            try:
                st = unpack_leader_state(raw)
            except PacketError:
                self._drop += 1
                continue
            if self.accept_src >= 0 and st.src_id != self.accept_src:
                self._drop += 1
                continue
            self._publish(st)
            self._ok += 1
            if self._ok % 20 == 1:
                self.pub_dbg.publish(
                    String(
                        data=(
                            f"ok={self._ok} drop={self._drop} seq={st.seq} "
                            f"vx={st.vx:.3f} wz={st.omega_z:.3f} yaw={st.yaw:.3f}"
                        )
                    )
                )

    def _publish(self, st) -> None:
        now = rospy.Time.now()
        dt = 0.0
        if self._last_t_ms is not None:
            dms = int(st.t_ms - self._last_t_ms) & 0xFFFFFFFF
            if dms > 0x7FFFFFFF:
                dms -= 0x100000000
            dt = max(0.0, min(0.5, dms / 1000.0))
        self._last_t_ms = st.t_ms
        if st.flags & FLAG_ODOM and dt > 1e-4:
            self._px += st.vx * math.cos(st.yaw) * dt
            self._py += st.vx * math.sin(st.yaw) * dt

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "leader_odom"
        odom.child_frame_id = self.frame_id
        odom.pose.pose.position.x = self._px
        odom.pose.pose.position.y = self._py
        odom.pose.pose.orientation = _quat_from_yaw(st.yaw)
        odom.twist.twist.linear.x = st.vx
        odom.twist.twist.angular.z = st.omega_z
        self.pub_odom.publish(odom)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = self.frame_id
        imu.orientation = odom.pose.pose.orientation
        imu.angular_velocity.z = st.omega_z
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        if st.flags & FLAG_GYRO:
            imu.angular_velocity_covariance[8] = 0.02 ** 2
        else:
            imu.angular_velocity_covariance[0] = -1.0
        self.pub_imu.publish(imu)

    def close(self) -> None:
        self._stop = True
        self.tr.close()


def main() -> None:
    rospy.init_node("follower_rx")
    node = FollowerRxNode()
    try:
        rospy.spin()
    finally:
        node.close()


if __name__ == "__main__":
    main()
