#!/usr/bin/env python3
"""编队控制律（无 ROS）：P + 头车速度前馈 + 指令限斜率，无 D。

槽位在从机体坐标：头车应出现在 (des_x, des_y)，x 前 y 左。
117 左后 1.5 m / 25° → 头车在从机右前方，bearing = -25°。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

DEFAULT_R = 1.5
DEFAULT_BEARING_ABS_DEG = 25.0
REAR_R = 2.5


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def slot_xy(r: float, bearing_deg: float) -> tuple[float, float]:
    rad = math.radians(float(bearing_deg))
    return float(r) * math.cos(rad), float(r) * math.sin(rad)


def slot_from_name(name: str, r: float | None = None) -> tuple[float, float, float, str]:
    """返回 (des_x, des_y, bearing_deg, slot)。"""
    key = (name or "left").strip().lower()
    if key in {"left", "cara_left", "117", "follower1"}:
        b = -DEFAULT_BEARING_ABS_DEG
        rr = DEFAULT_R if r is None else float(r)
        slot = "left"
    elif key in {"right", "118", "follower2"}:
        b = DEFAULT_BEARING_ABS_DEG
        rr = DEFAULT_R if r is None else float(r)
        slot = "right"
    elif key in {"rear", "119", "follower3"}:
        b = 0.0
        rr = REAR_R if r is None else float(r)
        slot = "rear"
    else:
        raise ValueError(f"unknown slot {name!r}")
    x, y = slot_xy(rr, b)
    return x, y, b, slot


def _slew(prev: float, target: float, max_rate: float, dt: float) -> float:
    if dt <= 0.0:
        return prev
    step = max_rate * dt
    delta = max(-step, min(step, target - prev))
    return prev + delta


@dataclass
class ControlGains:
    kp_x: float = 0.6
    kp_y: float = 0.8
    kp_yaw: float = 1.2
    v_max: float = 0.5
    v_min: float = 0.0
    w_max: float = 0.6
    a_max: float = 0.35
    alpha_max: float = 1.0
    # 头机线速度低于此值视为停车：从机 ω 强制 0，避免开机因角度原地转。
    # 不跟从机自己的 v 耦合——转弯/走圆时从机 v 可能被裁得很小，但仍需要 ω。
    v_leader_still_eps: float = 0.02


@dataclass
class ControlOut:
    v: float
    w: float
    v_raw: float
    w_raw: float
    v_ff: float
    err: float
    err_ratio: float
    ang_err: float
    px: float
    py: float
    des_x: float
    des_y: float


class FormationLaw:
    def __init__(self, des_x: float, des_y: float, gains: ControlGains | None = None) -> None:
        self.des_x = float(des_x)
        self.des_y = float(des_y)
        self.gains = gains or ControlGains()
        self._v = 0.0
        self._w = 0.0

    def reset(self) -> None:
        self._v = 0.0
        self._w = 0.0

    def compute(
        self,
        px: float,
        py: float,
        psi: float,
        v_leader: float,
        dt: float,
        *,
        hold: bool = False,
    ) -> ControlOut:
        g = self.gains
        des_len = max(math.hypot(self.des_x, self.des_y), 1e-3)
        err = math.hypot(px - self.des_x, py - self.des_y)
        err_ratio = err / des_len
        des_bear = math.atan2(self.des_y, self.des_x)
        act_bear = math.atan2(py, px)
        ang_err = abs(wrap_angle(des_bear - act_bear))

        if hold:
            v_raw = 0.0
            w_raw = 0.0
            v_ff = 0.0
        else:
            v_ff = max(0.0, float(v_leader) * math.cos(psi))
            v_raw = v_ff + g.kp_x * (px - self.des_x)
            w_raw = g.kp_y * (py - self.des_y) + g.kp_yaw * wrap_angle(psi)
            v_raw = max(g.v_min, min(g.v_max, v_raw))
            w_raw = max(-g.w_max, min(g.w_max, w_raw))
            if abs(float(v_leader)) <= g.v_leader_still_eps:
                w_raw = 0.0

        v = _slew(self._v, v_raw, g.a_max, dt)
        w = _slew(self._w, w_raw, g.alpha_max, dt)
        v = max(g.v_min, min(g.v_max, v))
        w = max(-g.w_max, min(g.w_max, w))
        self._v, self._w = v, w
        return ControlOut(
            v=v,
            w=w,
            v_raw=v_raw,
            w_raw=w_raw,
            v_ff=v_ff,
            err=err,
            err_ratio=err_ratio,
            ang_err=ang_err,
            px=px,
            py=py,
            des_x=self.des_x,
            des_y=self.des_y,
        )
