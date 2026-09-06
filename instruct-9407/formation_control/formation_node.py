#!/usr/bin/env python3
"""从机编队：相对 EKF → P + 头车 v 前馈 + 限斜率 → /cmd_vel。无 D。

默认 1.5 m / 25°。ENABLE_CMD 默认关。
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from controller import ControlGains, DEFAULT_R, FormationLaw, slot_from_name, slot_xy  # noqa: E402
from event_trigger import EventTrigger, EventTriggerConfig  # noqa: E402
from peer_stop import PeerStop, PeerStopConfig  # noqa: E402


def _as_bool(v) -> bool:
    if isinstance(v, bool):
        return v
    return str(v).strip().lower() in {"1", "true", "yes", "on"}


def _parse_id_list(raw: str) -> tuple[int, ...]:
    out: list[int] = []
    for part in str(raw or "").replace(";", ",").split(","):
        part = part.strip()
        if not part:
            continue
        out.append(int(part))
    return tuple(out)


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def _resolve_slot() -> tuple[float, float, float, str]:
    slot = str(rospy.get_param("~slot", "left")).strip().lower()
    r_param = rospy.get_param("~des_r", None)
    b_param = rospy.get_param("~des_bearing_deg", None)
    if slot in {"custom", "xy"}:
        des_x = float(rospy.get_param("~des_x", 1.36))
        des_y = float(rospy.get_param("~des_y", -0.63))
        bearing = math.degrees(math.atan2(des_y, des_x))
        return des_x, des_y, bearing, "custom"
    r = None if r_param is None else float(r_param)
    des_x, des_y, bearing, name = slot_from_name(slot, r)
    if b_param is not None:
        bearing = float(b_param)
        rr = DEFAULT_R if r is None else float(r)
        des_x, des_y = slot_xy(rr, bearing)
    return des_x, des_y, bearing, name


class FormationNode:
    def __init__(self) -> None:
        self.robot_id = str(rospy.get_param("~robot_id", "follower1"))
        self.des_x, self.des_y, self.des_bearing_deg, self.slot = _resolve_slot()
        self.enable_cmd = bool(rospy.get_param("~enable_cmd", False))
        self.pose_timeout = float(rospy.get_param("~pose_timeout", 1.0))
        self.leader_timeout = float(rospy.get_param("~leader_timeout", 0.5))
        gains = ControlGains(
            kp_x=float(rospy.get_param("~kp_x", 0.6)),
            kp_y=float(rospy.get_param("~kp_y", 0.8)),
            kp_yaw=float(rospy.get_param("~kp_yaw", 1.2)),
            v_max=float(rospy.get_param("~v_max", 0.5)),
            v_min=float(rospy.get_param("~v_min", 0.0)),
            w_max=float(rospy.get_param("~w_max", 0.6)),
            a_max=float(rospy.get_param("~a_max", 0.35)),
            alpha_max=float(rospy.get_param("~alpha_max", 1.0)),
            v_leader_still_eps=float(rospy.get_param("~v_leader_still_eps", 0.02)),
        )
        self.law = FormationLaw(self.des_x, self.des_y, gains)
        et_cfg = EventTriggerConfig(
            pos_eps_m=float(rospy.get_param("~tx_pos_eps", 0.08)),
            yaw_eps_rad=math.radians(float(rospy.get_param("~tx_yaw_eps_deg", 5.0))),
            max_period_s=float(rospy.get_param("~tx_max_period", 0.5)),
            min_period_s=float(rospy.get_param("~tx_min_period", 0.02)),
            err_eps_m=float(rospy.get_param("~tx_err_eps", 0.05)),
        )
        self.trigger = EventTrigger(et_cfg)
        self.peer_stop_en = _as_bool(rospy.get_param("~peer_stop", True))
        self.peer_stop = PeerStop(
            PeerStopConfig(
                body_width_m=float(rospy.get_param("~body_width_m", 0.416)),
                stop_mult=float(rospy.get_param("~peer_stop_mult", 1.5)),
                clear_margin_m=float(rospy.get_param("~peer_clear_margin_m", 0.15)),
                ema_alpha=float(rospy.get_param("~peer_ema_alpha", 0.3)),
                enter_n=int(rospy.get_param("~peer_enter_n", 5)),
                exit_n=int(rospy.get_param("~peer_exit_n", 10)),
                leader_id=int(rospy.get_param("~uwb_leader_id", 0)),
                peer_ids=_parse_id_list(str(rospy.get_param("~uwb_peer_ids", ""))),
            )
        )
        self._peer_status = self.peer_stop.update([], 0.0)
        self._last_peers_mono = 0.0
        self._px = self._py = None
        self._yaw = 0.0
        self._last_pose_t = 0.0
        self._v_leader = 0.0
        self._last_leader_t = 0.0
        self._have_leader_v = False
        self._last_tick_mono = time.monotonic()
        self._tx_window_t0 = time.monotonic()
        self._tx_window_count = 0

        self.pub_cmd = rospy.Publisher(
            str(rospy.get_param("~cmd_topic", "/cmd_vel")), Twist, queue_size=1
        )
        self.pub_err = rospy.Publisher("/formation/error", Float32, queue_size=5)
        self.pub_err_ratio = rospy.Publisher("/formation/error_ratio", Float32, queue_size=5)
        self.pub_angle_err = rospy.Publisher("/formation/angle_error_deg", Float32, queue_size=5)
        self.pub_tx = rospy.Publisher("/formation/tx_event", String, queue_size=10)
        self.pub_tx_flag = rospy.Publisher("/formation/tx_trigger", Bool, queue_size=10)
        self.pub_dbg = rospy.Publisher("/formation/debug", String, queue_size=5)
        self.pub_rate = rospy.Publisher("/formation/tx_rate_hz", Float32, queue_size=5)
        self.pub_peer_stop = rospy.Publisher("/formation/peer_stop", Bool, queue_size=5)

        rospy.Subscriber(
            str(rospy.get_param("~relative_pose_topic", "/relative_ekf/pose")),
            PoseStamped,
            self._rel_pose_cb,
            queue_size=10,
        )
        rospy.Subscriber(
            str(rospy.get_param("~relative_odom_topic", "/relative_ekf/odom")),
            Odometry,
            self._rel_odom_cb,
            queue_size=10,
        )
        rospy.Subscriber(
            str(rospy.get_param("~leader_odom_topic", "/leader/odom")),
            Odometry,
            self._leader_odom_cb,
            queue_size=10,
        )
        rospy.Subscriber(
            str(rospy.get_param("~uwb_peers_topic", "/uwb/peers")),
            String,
            self._uwb_peers_cb,
            queue_size=10,
        )

        rate = float(rospy.get_param("~control_rate", 20.0))
        self._dt_nom = 1.0 / max(rate, 1.0)
        self._timer = rospy.Timer(rospy.Duration(self._dt_nom), self._tick)
        rospy.loginfo(
            "formation_control id=%s slot=%s r/bearing=%.2fm/%.1fdeg des=(%.3f,%.3f) "
            "cmd=%s vmax=%.2f wmax=%.2f peer_stop=%s stop_m=%.3f",
            self.robot_id,
            self.slot,
            math.hypot(self.des_x, self.des_y),
            self.des_bearing_deg,
            self.des_x,
            self.des_y,
            self.enable_cmd,
            gains.v_max,
            gains.w_max,
            self.peer_stop_en,
            self.peer_stop.stop_m,
        )

    def _rel_pose_cb(self, msg: PoseStamped) -> None:
        self._px = float(msg.pose.position.x)
        self._py = float(msg.pose.position.y)
        self._yaw = _yaw_from_quat(msg.pose.orientation)
        self._last_pose_t = rospy.Time.now().to_sec()

    def _rel_odom_cb(self, msg: Odometry) -> None:
        self._px = float(msg.pose.pose.position.x)
        self._py = float(msg.pose.pose.position.y)
        self._yaw = _yaw_from_quat(msg.pose.pose.orientation)
        self._last_pose_t = rospy.Time.now().to_sec()

    def _leader_odom_cb(self, msg: Odometry) -> None:
        self._v_leader = float(msg.twist.twist.linear.x)
        self._last_leader_t = rospy.Time.now().to_sec()
        self._have_leader_v = True

    def _uwb_peers_cb(self, msg: String) -> None:
        if not self.peer_stop_en:
            return
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        nodes = []
        for it in data.get("nodes") or []:
            try:
                nodes.append((int(it["id"]), float(it["d"])))
            except (KeyError, TypeError, ValueError):
                continue
        self._peer_status = self.peer_stop.update(nodes, time.monotonic())
        self._last_peers_mono = time.monotonic()

    def _tick(self, _evt) -> None:
        now_m = time.monotonic()
        dt = min(0.2, max(1e-3, now_m - self._last_tick_mono))
        self._last_tick_mono = now_m
        if self.peer_stop_en and (now_m - self._last_peers_mono) > self.peer_stop.cfg.stale_s:
            self._peer_status = self.peer_stop.update([], now_m)
        if self._px is None or self._py is None:
            return
        now = rospy.Time.now().to_sec()
        hold = (now - self._last_pose_t) > self.pose_timeout
        peer_hit = bool(self.peer_stop_en and self._peer_status.blocked)
        if peer_hit:
            hold = True
        v_leader = 0.0
        if self._have_leader_v and (now - self._last_leader_t) <= self.leader_timeout:
            v_leader = self._v_leader
        out = self.law.compute(self._px, self._py, self._yaw, v_leader, dt, hold=hold)

        self.pub_err.publish(Float32(data=out.err))
        self.pub_err_ratio.publish(Float32(data=out.err_ratio))
        self.pub_angle_err.publish(Float32(data=math.degrees(out.ang_err)))
        self.pub_peer_stop.publish(Bool(data=peer_hit))

        if self.enable_cmd:
            tw = Twist()
            if peer_hit:
                tw.linear.x = 0.0
                tw.angular.z = 0.0
            else:
                tw.linear.x = out.v
                tw.angular.z = out.w
            self.pub_cmd.publish(tw)

        des_yaw = math.atan2(self.des_y, self.des_x)
        ang_err_ratio = out.ang_err / max(abs(des_yaw) if abs(des_yaw) > 1e-3 else math.pi, 1e-3)
        if self.trigger.should_transmit(self._px, self._py, self._yaw, out.err):
            self._tx_window_count += 1
            payload = {
                "robot_id": self.robot_id,
                "slot": self.slot,
                "stamp": now,
                "rel_x": round(self._px, 4),
                "rel_y": round(self._py, 4),
                "des_x": round(self.des_x, 4),
                "des_y": round(self.des_y, 4),
                "error_m": round(out.err, 4),
                "error_ratio": round(out.err_ratio, 4),
                "angle_error_deg": round(math.degrees(out.ang_err), 2),
                "angle_error_ratio": round(ang_err_ratio, 4),
                "cmd_v": round(out.v, 3),
                "cmd_w": round(out.w, 3),
                "v_ff": round(out.v_ff, 3),
                "hold": hold,
            }
            self.pub_tx.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            self.pub_tx_flag.publish(Bool(data=True))

        if now_m - self._tx_window_t0 >= 1.0:
            rate_hz = self._tx_window_count / max(now_m - self._tx_window_t0, 1e-6)
            self.pub_rate.publish(Float32(data=rate_hz))
            self._tx_window_t0 = now_m
            self._tx_window_count = 0

        dbg = {
            "robot_id": self.robot_id,
            "slot": self.slot,
            "px": round(self._px, 3),
            "py": round(self._py, 3),
            "des_x": round(self.des_x, 3),
            "des_y": round(self.des_y, 3),
            "bearing_deg": round(self.des_bearing_deg, 1),
            "error_m": round(out.err, 3),
            "error_ratio": round(out.err_ratio, 3),
            "angle_error_deg": round(math.degrees(out.ang_err), 2),
            "v": round(out.v, 3),
            "w": round(out.w, 3),
            "v_raw": round(out.v_raw, 3),
            "w_raw": round(out.w_raw, 3),
            "v_ff": round(out.v_ff, 3),
            "v_leader": round(v_leader, 3),
            "leader_still": abs(v_leader) <= self.law.gains.v_leader_still_eps,
            "hold": hold,
            "peer_stop": peer_hit,
            "peer_id": self._peer_status.reason_id,
            "peer_d": self._peer_status.d_filt,
            "peer_stop_m": round(self._peer_status.stop_m, 3),
            "enable_cmd": self.enable_cmd,
            "v_max": round(self.law.gains.v_max, 3),
            "w_max": round(self.law.gains.w_max, 3),
            "tx_count": self.trigger.tx_count,
        }
        self.pub_dbg.publish(String(data=json.dumps(dbg, ensure_ascii=False)))


def main() -> None:
    rospy.init_node("formation_control")
    FormationNode()
    rospy.spin()


if __name__ == "__main__":
    main()
