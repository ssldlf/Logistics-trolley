"""事件触发通信：状态变化超阈值或超时才发包，并限制最高触发频率。"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass
class EventTriggerConfig:
    pos_eps_m: float = 0.08
    yaw_eps_rad: float = math.radians(5.0)
    max_period_s: float = 0.5  # 最长多久必须发一次
    min_period_s: float = 0.01  # 最高 100 Hz（远低于 500 Hz 考核上限）
    err_eps_m: float = 0.05  # 编队误差变化触发


class EventTrigger:
    def __init__(self, cfg: Optional[EventTriggerConfig] = None) -> None:
        self.cfg = cfg or EventTriggerConfig()
        self._last_tx_wall = 0.0
        self._last_pose: Optional[Tuple[float, float, float]] = None
        self._last_err: Optional[float] = None
        self.tx_count = 0
        self.skip_count = 0

    def should_transmit(
        self,
        px: float,
        py: float,
        yaw: float,
        formation_err_m: float,
        now: Optional[float] = None,
    ) -> bool:
        now = time.monotonic() if now is None else float(now)
        dt = now - self._last_tx_wall
        if dt < self.cfg.min_period_s:
            self.skip_count += 1
            return False

        reason_timeout = dt >= self.cfg.max_period_s
        reason_pose = False
        reason_err = False
        if self._last_pose is not None:
            dpx = px - self._last_pose[0]
            dpy = py - self._last_pose[1]
            dyaw = abs(math.atan2(math.sin(yaw - self._last_pose[2]), math.cos(yaw - self._last_pose[2])))
            reason_pose = math.hypot(dpx, dpy) >= self.cfg.pos_eps_m or dyaw >= self.cfg.yaw_eps_rad
        else:
            reason_pose = True
        if self._last_err is not None:
            reason_err = abs(formation_err_m - self._last_err) >= self.cfg.err_eps_m
        else:
            reason_err = True

        if reason_timeout or reason_pose or reason_err:
            self._last_tx_wall = now
            self._last_pose = (px, py, yaw)
            self._last_err = formation_err_m
            self.tx_count += 1
            return True
        self.skip_count += 1
        return False

    def tx_rate_hz(self, window_s: float = 1.0) -> float:
        # 粗略：用最近一次间隔无法精确，节点侧用计数器统计
        return float(self.tx_count)
