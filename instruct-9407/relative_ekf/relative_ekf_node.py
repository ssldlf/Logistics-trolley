#!/usr/bin/env python3
"""相对位置 EKF：相机距离/方位 + UWB 距离 + D435i IMU。"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rospy
from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

from ekf import (  # noqa: E402
    EkfConfig,
    RelativeEKF,
    cartesian_cam_to_polar,
    clip_finite,
    depth_bearing_to_polar,
    imu_optical_to_base,
    sanitize_increment,
    wrap_angle,
)

try:
    from visualization_msgs.msg import Marker
except Exception:
    Marker = None


def _yaw_from_quat(q: Quaternion) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def _quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw * 0.5)
    q.z = math.sin(yaw * 0.5)
    return q


def _odom_increment(prev: Odometry, cur: Odometry):
    yaw0 = _yaw_from_quat(prev.pose.pose.orientation)
    yaw1 = _yaw_from_quat(cur.pose.pose.orientation)
    ddx = cur.pose.pose.position.x - prev.pose.pose.position.x
    ddy = cur.pose.pose.position.y - prev.pose.pose.position.y
    c, s = math.cos(yaw0), math.sin(yaw0)
    dx = c * ddx + s * ddy
    dy = -s * ddx + c * ddy
    dth = wrap_angle(yaw1 - yaw0)
    dt = (cur.header.stamp - prev.header.stamp).to_sec()
    return dt, dx, dy, dth


class RelativeEkfNode:
    def __init__(self) -> None:
        cfg = EkfConfig(
            sigma_cam_r=float(rospy.get_param("~sigma_cam_r", 0.12)),
            sigma_cam_th=math.radians(float(rospy.get_param("~sigma_cam_th_deg", 3.0))),
            sigma_uwb=float(rospy.get_param("~sigma_uwb", 0.10)),
            sigma_acc=float(rospy.get_param("~sigma_acc", 0.8)),
            cam_x=float(rospy.get_param("~cam_x", 0.10)),
            cam_y=float(rospy.get_param("~cam_y", 0.0)),
            cam_yaw=math.radians(float(rospy.get_param("~cam_yaw_deg", 0.0))),
            uwb_x=float(rospy.get_param("~uwb_x", 0.0)),
            uwb_y=float(rospy.get_param("~uwb_y", 0.0)),
            camera_model=str(rospy.get_param("~camera_model", "ekf")),
            adaptive=bool(rospy.get_param("~adaptive", True)),
            adapt_alpha=float(rospy.get_param("~adapt_alpha", 0.08)),
            max_gyro_z=float(rospy.get_param("~max_gyro_z", 4.0)),
            max_odom_v=float(rospy.get_param("~max_odom_v", 2.5)),
            max_odom_step=float(rospy.get_param("~max_odom_step", 0.60)),
            max_dtheta_step=float(rospy.get_param("~max_dtheta_step", 2.0)),
        )
        self.ekf = RelativeEKF(cfg)
        self.frame_id = str(rospy.get_param("~frame_id", "base_link"))
        self.uwb_remote_id = int(rospy.get_param("~uwb_remote_id", -1))
        self.min_cam_r = float(rospy.get_param("~min_cam_r", 0.15))
        self.max_cam_r = float(rospy.get_param("~max_cam_r", 12.0))
        self.min_uwb_r = float(rospy.get_param("~min_uwb_r", 0.15))
        self.max_uwb_r = float(rospy.get_param("~max_uwb_r", 50.0))
        self.cam_min_dt = float(rospy.get_param("~cam_min_dt", 0.08))
        self.require_cam_valid = bool(rospy.get_param("~require_cam_valid", True))
        self._cam_valid = True  # 无 valid 话题时默认允许
        self.imu_frame = str(rospy.get_param("~imu_frame", "optical"))
        self.leader_imu_frame = str(rospy.get_param("~leader_imu_frame", "base"))
        self.use_imu_accel = bool(rospy.get_param("~use_imu_accel", True))
        self.accel_leak = float(rospy.get_param("~accel_leak", 2.5))
        self.gyro_deadzone = float(rospy.get_param("~gyro_deadzone", 0.02))

        self._last_odom = None
        self._last_odom_wall = None
        self._last_ego_odom = None
        self._last_ego_wall = None
        self._last_imu_stamp = None
        self._last_imu_wall = 0.0
        self._have_combined_imu = False
        self._gyro_bias_z = 0.0
        self._leader_gyro_bias = 0.0
        self._v_ego = [0.0, 0.0]
        self._last_accel = (0.0, 0.0)
        self._omega_f = 0.0
        self._omega_l = 0.0
        self._v_f = 0.0
        self._v_l = 0.0
        self._have_ego_odom = False
        self._have_leader_odom = False
        self._last_cam_wall = None
        self._last_cam_stamp = None
        self._last_uwb_stamp = None
        self._cam_dist = None
        self._cam_bear = None
        self._last_sensor = {
            "odom": None,
            "ego_odom": None,
            "imu": None,
            "leader_imu": None,
            "cam": None,
            "uwb": None,
        }
        self._stats = {
            "cam_ok": 0,
            "cam_rej": 0,
            "uwb_ok": 0,
            "uwb_rej": 0,
            "pred": 0,
            "pred_twist": 0,
            "pred_ego": 0,
            "pred_imu": 0,
            "pred_rel": 0,
            "vel_ok": 0,
            "vel_rej": 0,
            "imu_clip": 0,
            "odom_skip": 0,
            "odom_v_clip": 0,
        }

        self.pub_pose = rospy.Publisher("/relative_ekf/pose", PoseStamped, queue_size=5)
        self.pub_odom = rospy.Publisher("/relative_ekf/odom", Odometry, queue_size=5)
        self.pub_point = rospy.Publisher("/relative_ekf/point", PointStamped, queue_size=5)
        self.pub_range = rospy.Publisher("/relative_ekf/range", Float32, queue_size=5)
        self.pub_bear = rospy.Publisher("/relative_ekf/bearing", Float32, queue_size=5)
        self.pub_bear_deg = rospy.Publisher("/relative_ekf/bearing_deg", Float32, queue_size=5)
        self.pub_dbg = rospy.Publisher("/relative_ekf/debug", String, queue_size=5)
        self.pub_marker = None
        if Marker is not None:
            self.pub_marker = rospy.Publisher("/relative_ekf/marker", Marker, queue_size=5)

        # 从机 IMU（时钟：高频率预测）
        rospy.Subscriber(
            str(rospy.get_param("~imu_topic", "/camera/imu")),
            Imu,
            self._combined_imu_cb,
            queue_size=50,
        )
        rospy.Subscriber(
            str(rospy.get_param("~gyro_topic", "/camera/gyro/sample")),
            Imu,
            self._gyro_cb,
            queue_size=50,
        )
        rospy.Subscriber(
            str(rospy.get_param("~accel_topic", "/camera/accel/sample")),
            Imu,
            self._accel_cb,
            queue_size=50,
        )
        leader_imu = str(rospy.get_param("~leader_imu_topic", "/leader/imu")).strip()
        if leader_imu:
            rospy.Subscriber(leader_imu, Imu, self._leader_imu_cb, queue_size=50)
            rospy.loginfo("订阅头机 IMU %s", leader_imu)
        leader_odom = str(rospy.get_param("~leader_odom_topic", "/leader/odom")).strip()
        odom_alias = str(rospy.get_param("~odom_topic", "")).strip()
        if odom_alias:
            leader_odom = odom_alias
        if leader_odom:
            rospy.Subscriber(leader_odom, Odometry, self._target_odom_cb, queue_size=20)
            rospy.loginfo("订阅头机 odom %s（预测平移/速度）", leader_odom)
        ego_topic = str(rospy.get_param("~ego_odom_topic", "")).strip()
        if ego_topic:
            rospy.Subscriber(ego_topic, Odometry, self._ego_odom_cb, queue_size=20)
            rospy.loginfo("订阅从机 odom %s", ego_topic)
        rospy.Subscriber(
            str(rospy.get_param("~cam_valid_topic", "/yolo_detect/robot/valid")),
            Bool,
            self._cam_valid_cb,
            queue_size=5,
        )
        # 2) 相机距离 + 方位（用户指定的主入口；同一帧由 yolo_detect 成对发出）
        rospy.Subscriber(
            str(rospy.get_param("~cam_distance_topic", "/yolo_detect/robot/distance")),
            Float32,
            self._cam_dist_cb,
            queue_size=5,
        )
        rospy.Subscriber(
            str(rospy.get_param("~cam_bearing_topic", "/yolo_detect/robot/bearing")),
            Float32,
            self._cam_bear_cb,
            queue_size=5,
        )
        # 同信息的原子打包，作备份；与距离/方位 80ms 内只更新一次
        if bool(rospy.get_param("~use_cam_point", True)):
            rospy.Subscriber(
                str(rospy.get_param("~cam_point_topic", "/yolo_detect/robot/point")),
                PointStamped,
                self._cam_point_cb,
                queue_size=5,
            )
        if bool(rospy.get_param("~use_cam_json", False)):
            rospy.Subscriber(
                str(rospy.get_param("~cam_json_topic", "/yolo_detect/detections")),
                String,
                self._cam_json_cb,
                queue_size=5,
            )
        # 3) UWB 距离
        rospy.Subscriber(
            str(rospy.get_param("~uwb_distance_topic", "/uwb/distance")),
            Float32,
            self._uwb_float_cb,
            queue_size=10,
        )
        self._subscribe_optional_uwb()

        rate = float(rospy.get_param("~publish_rate", 20.0))
        self._timer = rospy.Timer(rospy.Duration(1.0 / max(rate, 1.0)), self._tick)

        rospy.loginfo(
            "relative_ekf 就绪 model=%s adaptive=%s 预测=两车IMU/odom 更新=相机+UWB",
            cfg.camera_model,
            cfg.adaptive,
        )

    def _cam_valid_cb(self, msg) -> None:
        self._cam_valid = bool(msg.data)

    def _subscribe_optional_uwb(self) -> None:
        ranges_topic = str(rospy.get_param("~uwb_ranges_topic", "/uwb/ranges"))
        nlink_topic = str(rospy.get_param("~nlink_topic", "nlink_linktrack_nodeframe2"))
        try:
            from uwb_distance.msg import UwbRangeArray

            rospy.Subscriber(ranges_topic, UwbRangeArray, self._uwb_array_cb, queue_size=10)
            rospy.loginfo("订阅 UwbRangeArray %s", ranges_topic)
        except Exception:
            rospy.loginfo("未找到 uwb_distance.msg，使用 %s (Float32)", "/uwb/distance")
        try:
            from nlink_parser.msg import LinktrackNodeframe2

            rospy.Subscriber(nlink_topic, LinktrackNodeframe2, self._nlink2_cb, queue_size=10)
            rospy.loginfo("订阅 nlink %s", nlink_topic)
        except Exception:
            rospy.logdebug("未找到 nlink_parser.msg")
        try:
            from sensor_msgs.msg import Range

            rospy.Subscriber(
                str(rospy.get_param("~uwb_range_msg_topic", "/uwb/range")),
                Range,
                self._uwb_range_msg_cb,
                queue_size=10,
            )
        except Exception:
            pass

    def _age(self, key: str) -> float:
        t = self._last_sensor.get(key)
        if t is None:
            return -1.0
        return (rospy.Time.now() - t).to_sec()

    def _touch(self, key: str, stamp=None) -> None:
        self._last_sensor[key] = stamp if stamp is not None else rospy.Time.now()

    def _combined_imu_cb(self, msg: Imu) -> None:
        self._imu_cb(msg, source="imu")

    def _gyro_cb(self, msg: Imu) -> None:
        self._imu_cb(msg, source="gyro")

    def _accel_cb(self, msg: Imu) -> None:
        ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
        if self.imu_frame == "base":
            self._last_accel = (float(ax), float(ay))
        else:
            _, ax_b, ay_b = imu_optical_to_base(0.0, 0.0, 0.0, ax, ay, az)
            self._last_accel = (ax_b, ay_b)

    def _decode_imu_omega(self, msg: Imu, frame: str, bias_attr: str):
        gx = float(msg.angular_velocity.x)
        gy = float(msg.angular_velocity.y)
        gz = float(msg.angular_velocity.z)
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        if frame == "base":
            omega_z, ax_b, ay_b = gz, ax, ay
        else:
            omega_z, ax_b, ay_b = imu_optical_to_base(gx, gy, gz, ax, ay, az)
        bias = getattr(self, bias_attr)
        if abs(omega_z) < 0.04:
            bias = 0.995 * bias + 0.005 * omega_z
            setattr(self, bias_attr, bias)
        omega_z -= bias
        if abs(omega_z) < self.gyro_deadzone:
            omega_z = 0.0
        omega_z, hit = clip_finite(omega_z, self.ekf.cfg.max_gyro_z)
        if hit:
            self._stats["imu_clip"] += 1
        return omega_z, ax_b, ay_b

    def _follower_imu_fresh(self) -> bool:
        return self._age("imu") >= 0.0 and self._age("imu") < 0.25

    def _leader_imu_cb(self, msg: Imu) -> None:
        omega_z, _, _ = self._decode_imu_omega(msg, self.leader_imu_frame, "_leader_gyro_bias")
        self._omega_l = omega_z
        self._touch("leader_imu", msg.header.stamp)
        if self._follower_imu_fresh():
            return
        # 从机 IMU 不在时，用头机 IMU 当预测时钟
        now_wall = rospy.Time.now().to_sec()
        stamp = msg.header.stamp
        if self._last_imu_stamp is None:
            self._last_imu_stamp = stamp
            self._last_imu_wall = now_wall
            return
        dt = (stamp - self._last_imu_stamp).to_sec()
        if dt <= 1e-5:
            dt = now_wall - self._last_imu_wall
        if dt <= 1e-5 or dt > 0.25:
            self._last_imu_stamp = stamp
            self._last_imu_wall = now_wall
            return
        self._run_predict(dt, dth_f=self._omega_f * dt, dth_l=omega_z * dt)
        self._last_imu_stamp = stamp
        self._last_imu_wall = now_wall

    def _run_predict(self, dt: float, dth_f: float, dth_l: float) -> None:
        if self._have_ego_odom:
            dx_f, dy_f = self._v_f * dt, 0.0
        else:
            dx_f, dy_f = self._v_ego[0] * dt, self._v_ego[1] * dt
        dx_l = self._v_l * dt if self._have_leader_odom else 0.0
        self.ekf.predict_relative(dt, dx_f, dy_f, dth_f, dx_l, 0.0, dth_l)
        self._stats["pred_rel"] += 1

    def _imu_cb(self, msg: Imu, source: str = "imu") -> None:
        if source == "imu":
            self._have_combined_imu = True
        elif source == "gyro" and self._have_combined_imu:
            return
        now_wall = rospy.Time.now().to_sec()
        omega_z, ax_b, ay_b = self._decode_imu_omega(msg, self.imu_frame, "_gyro_bias_z")
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        if abs(ax) + abs(ay) + abs(az) < 1e-6:
            ax_b, ay_b = self._last_accel
        self._omega_f = omega_z

        stamp = msg.header.stamp
        if self._last_imu_stamp is None:
            self._last_imu_stamp = stamp
            self._last_imu_wall = now_wall
            self._touch("imu", stamp)
            return
        dt = (stamp - self._last_imu_stamp).to_sec()
        if dt <= 1e-5:
            dt = now_wall - self._last_imu_wall
        if dt <= 1e-5 or dt > 0.25:
            self._last_imu_stamp = stamp
            self._last_imu_wall = now_wall
            return
        if self.use_imu_accel and not self._have_ego_odom:
            self._v_ego[0] += ax_b * dt
            self._v_ego[1] += ay_b * dt
            leak = math.exp(-self.accel_leak * dt)
            self._v_ego[0] *= leak
            self._v_ego[1] *= leak
        dth_l = self._omega_l * dt
        self._run_predict(dt, dth_f=omega_z * dt, dth_l=dth_l)
        self._stats["pred_imu"] += 1
        self._last_imu_stamp = stamp
        self._last_imu_wall = now_wall
        self._touch("imu", stamp)

    # ---- 头机 odom：刷新 v_L；无从机 IMU 时用位姿增量预测 ----
    def _target_odom_cb(self, msg: Odometry) -> None:
        self._touch("odom", msg.header.stamp)
        v_raw = float(msg.twist.twist.linear.x)
        self._v_l, hitv = clip_finite(v_raw, self.ekf.cfg.max_odom_v)
        if hitv:
            self._stats["odom_v_clip"] += 1
        self._have_leader_odom = True
        if not self._follower_imu_fresh() and abs(self._omega_l) < 1e-6:
            w, _ = clip_finite(float(msg.twist.twist.angular.z), self.ekf.cfg.max_gyro_z)
            if abs(w) > abs(self._omega_l):
                self._omega_l = w
        now_wall = rospy.Time.now()
        if self._last_odom is None:
            self._last_odom = msg
            self._last_odom_wall = now_wall
            return
        dt, dx, dy, dth = _odom_increment(self._last_odom, msg)
        if dt <= 1e-6 and self._last_odom_wall is not None:
            dt = (now_wall - self._last_odom_wall).to_sec()
        self._last_odom = msg
        self._last_odom_wall = now_wall
        if dt <= 0.0 or dt > 0.5:
            return
        dx, dy, dth, rej = sanitize_increment(
            dx, dy, dth, self.ekf.cfg.max_odom_step, self.ekf.cfg.max_dtheta_step
        )
        if rej:
            self._stats["odom_skip"] += 1
            return
        if self._follower_imu_fresh():
            v = self._v_l
            vy_b, _ = clip_finite(float(msg.twist.twist.linear.y), self.ekf.cfg.max_odom_v)
            if abs(v) + abs(vy_b) > 1e-4:
                ok = self.ekf.update_target_vel(v, vy_b)
                self._stats["vel_ok" if ok else "vel_rej"] += 1
            return
        dth_use = 0.0 if self._age("leader_imu") >= 0.0 and self._age("leader_imu") < 0.25 else dth
        self.ekf.predict_relative(dt, 0.0, 0.0, 0.0, dx, dy, dth_use)
        self._stats["pred"] += 1

    def _ego_odom_cb(self, msg: Odometry) -> None:
        self._touch("ego_odom", msg.header.stamp)
        self._v_f, hitv = clip_finite(float(msg.twist.twist.linear.x), self.ekf.cfg.max_odom_v)
        if hitv:
            self._stats["odom_v_clip"] += 1
        self._have_ego_odom = True
        now_wall = rospy.Time.now()
        if self._last_ego_odom is None:
            self._last_ego_odom = msg
            self._last_ego_wall = now_wall
            return
        dt, dx, dy, dth = _odom_increment(self._last_ego_odom, msg)
        if dt <= 1e-6 and self._last_ego_wall is not None:
            dt = (now_wall - self._last_ego_wall).to_sec()
        self._last_ego_odom = msg
        self._last_ego_wall = now_wall
        if dt <= 0.0 or dt > 0.5:
            return
        dx, dy, dth, rej = sanitize_increment(
            dx, dy, dth, self.ekf.cfg.max_odom_step, self.ekf.cfg.max_dtheta_step
        )
        if rej:
            self._stats["odom_skip"] += 1
            return
        if self._follower_imu_fresh():
            return
        self.ekf.predict_relative(dt, dx, dy, dth, 0.0, 0.0, 0.0)
        self._stats["pred_ego"] += 1

    # ---- camera ----
    def _cam_point_cb(self, msg: PointStamped) -> None:
        self._apply_camera_polar(*cartesian_cam_to_polar(msg.point.z, msg.point.x), msg.header.stamp)

    def _cam_json_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        dets = data.get("detections") or []
        target = str(data.get("target_class") or "robot").lower()
        best = None
        for d in dets:
            if str(d.get("class_name") or "").lower() != target:
                continue
            if d.get("distance_m") is None or d.get("bearing_rad") is None:
                continue
            if best is None or float(d.get("score") or 0) > float(best.get("score") or 0):
                best = d
        if best is None:
            return
        stamp = rospy.Time.from_sec(float(data.get("stamp") or rospy.Time.now().to_sec()))
        x_cam = best.get("x_cam_m")
        if x_cam is not None:
            r, th = cartesian_cam_to_polar(float(best["distance_m"]), float(x_cam))
        else:
            r, th = depth_bearing_to_polar(float(best["distance_m"]), float(best["bearing_rad"]))
        self._apply_camera_polar(r, th, stamp)

    def _cam_dist_cb(self, msg: Float32) -> None:
        self._cam_dist = (rospy.Time.now(), float(msg.data))
        self._try_cam_floats()

    def _cam_bear_cb(self, msg: Float32) -> None:
        self._cam_bear = (rospy.Time.now(), float(msg.data))
        self._try_cam_floats()

    def _try_cam_floats(self) -> None:
        if self._cam_dist is None or self._cam_bear is None:
            return
        t0, dist = self._cam_dist
        t1, bear = self._cam_bear
        if abs((t0 - t1).to_sec()) > 0.08:
            return
        r, th = depth_bearing_to_polar(dist, bear)
        self._apply_camera_polar(r, th, t0)

    def _stamp_key(self, stamp) -> float:
        try:
            return round(stamp.to_sec(), 3)
        except Exception:
            return round(rospy.Time.now().to_sec(), 3)

    def _apply_camera_polar(self, r: float, th: float, stamp) -> None:
        if self.require_cam_valid and not self._cam_valid:
            self._stats["cam_rej"] += 1
            return
        if r < self.min_cam_r or r > self.max_cam_r or not math.isfinite(r):
            return
        now = rospy.Time.now().to_sec()
        if self._last_cam_wall is not None and (now - self._last_cam_wall) < self.cam_min_dt:
            return
        key = self._stamp_key(stamp)
        if self._last_cam_stamp is not None and abs(key - self._last_cam_stamp) < 1e-4:
            return
        ok = self.ekf.update_camera(r, th)
        self._last_cam_stamp = key
        self._last_cam_wall = now
        self._touch("cam", stamp)
        self._stats["cam_ok" if ok else "cam_rej"] += 1

    # ---- uwb ----
    def _uwb_float_cb(self, msg: Float32) -> None:
        self._apply_uwb(float(msg.data), rospy.Time.now())

    def _uwb_range_msg_cb(self, msg) -> None:
        self._apply_uwb(float(msg.range), msg.header.stamp)

    def _uwb_array_cb(self, msg) -> None:
        r = self._pick_uwb_range(msg.ranges)
        if r is not None:
            self._apply_uwb(r, msg.header.stamp)

    def _nlink2_cb(self, msg) -> None:
        if not msg.nodes:
            return
        if self.uwb_remote_id >= 0:
            for n in msg.nodes:
                if int(n.id) == self.uwb_remote_id:
                    self._apply_uwb(float(n.dis), rospy.Time.now())
                    return
        self._apply_uwb(float(msg.nodes[0].dis), rospy.Time.now())

    def _pick_uwb_range(self, ranges):
        if not ranges:
            return None
        if self.uwb_remote_id >= 0:
            for it in ranges:
                if int(getattr(it, "remote_id", -1)) == self.uwb_remote_id:
                    return float(it.distance)
        return float(ranges[0].distance)

    def _apply_uwb(self, r: float, stamp) -> None:
        if r < self.min_uwb_r or r > self.max_uwb_r or not math.isfinite(r):
            return
        key = self._stamp_key(stamp)
        if self._last_uwb_stamp is not None and abs(key - self._last_uwb_stamp) < 1e-4:
            return
        ok = self.ekf.update_uwb(r)
        self._last_uwb_stamp = key
        self._touch("uwb", stamp)
        self._stats["uwb_ok" if ok else "uwb_rej"] += 1

    # ---- publish ----
    def _tick(self, _evt) -> None:
        if not self.ekf.initialized or self.ekf.x is None or self.ekf.P is None:
            return
        now = rospy.Time.now()
        px, py = float(self.ekf.x[0]), float(self.ekf.x[1])
        vx, vy = float(self.ekf.x[2]), float(self.ekf.x[3])
        rng, bear = math.hypot(px, py), math.atan2(py, px)
        P = self.ekf.P

        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = px
        pose.pose.position.y = py
        pose.pose.orientation = _quat_from_yaw(bear)
        self.pub_pose.publish(pose)

        pt = PointStamped()
        pt.header = pose.header
        pt.point.x = px
        pt.point.y = py
        self.pub_point.publish(pt)

        od = Odometry()
        od.header = pose.header
        od.child_frame_id = "relative_target"
        od.pose.pose = pose.pose
        cov = np.zeros(36)
        cov[0] = float(P[0, 0])
        cov[1] = float(P[0, 1])
        cov[6] = float(P[1, 0])
        cov[7] = float(P[1, 1])
        od.pose.covariance = cov.tolist()
        od.twist.twist.linear.x = vx
        od.twist.twist.linear.y = vy
        tcov = np.zeros(36)
        tcov[0] = float(P[2, 2])
        tcov[1] = float(P[2, 3])
        tcov[6] = float(P[3, 2])
        tcov[7] = float(P[3, 3])
        od.twist.covariance = tcov.tolist()
        self.pub_odom.publish(od)

        self.pub_range.publish(Float32(data=rng))
        self.pub_bear.publish(Float32(data=bear))
        self.pub_bear_deg.publish(Float32(data=math.degrees(bear)))
        self._publish_marker(pose.header, px, py)

        dbg = {
            "px": round(px, 4),
            "py": round(py, 4),
            "vx": round(vx, 4),
            "vy": round(vy, 4),
            "psi_deg": round(math.degrees(float(self.ekf.x[4])), 2),
            "range_m": round(rng, 4),
            "bearing_deg": round(math.degrees(bear), 2),
            "std_x": round(math.sqrt(max(P[0, 0], 0.0)), 4),
            "std_y": round(math.sqrt(max(P[1, 1], 0.0)), 4),
            "camera_model": self.ekf.cfg.camera_model,
            "adaptive": {
                "enabled": self.ekf.cfg.adaptive,
                "r_scale_cam": round(self.ekf.r_scale_cam, 3),
                "r_scale_uwb": round(self.ekf.r_scale_uwb, 3),
                "nis_cam": None
                if self.ekf.last_nis_cam is None
                else round(self.ekf.last_nis_cam, 3),
                "nis_uwb": None
                if self.ekf.last_nis_uwb is None
                else round(self.ekf.last_nis_uwb, 3),
            },
            "age_s": {
                "imu": round(self._age("imu"), 3),
                "leader_imu": round(self._age("leader_imu"), 3),
                "cam": round(self._age("cam"), 3),
                "uwb": round(self._age("uwb"), 3),
                "leader_odom": round(self._age("odom"), 3),
                "ego_odom": round(self._age("ego_odom"), 3),
            },
            "imu": {
                "v_ego_x": round(self._v_ego[0], 3),
                "v_ego_y": round(self._v_ego[1], 3),
                "gyro_bias_z": round(self._gyro_bias_z, 4),
            },
            "stats": self._stats,
        }
        self.pub_dbg.publish(String(data=json.dumps(dbg, ensure_ascii=False)))

    def _publish_marker(self, header, px: float, py: float) -> None:
        if self.pub_marker is None or Marker is None:
            return
        m = Marker()
        m.header = header
        m.ns = "relative_ekf"
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = px
        m.pose.position.y = py
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.18
        m.color.r, m.color.g, m.color.b, m.color.a = 0.15, 0.85, 0.25, 0.9
        m.lifetime = rospy.Duration(0.3)
        self.pub_marker.publish(m)


def main() -> None:
    rospy.init_node("relative_ekf")
    RelativeEkfNode()
    rospy.spin()


if __name__ == "__main__":
    main()
