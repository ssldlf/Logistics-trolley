"""RealSense 深度 + 相机内参 → 距离与水平方位角。"""
from __future__ import annotations

import math
from typing import Iterable

import numpy as np


def parse_camera_k(msg) -> tuple[float, float, float, float]:
    k = msg.K
    return float(k[0]), float(k[4]), float(k[2]), float(k[5])  # fx, fy, cx, cy


def depth_at_pixel(depth_m: np.ndarray, u: int, v: int, patch: int = 5) -> float | None:
    h, w = depth_m.shape[:2]
    u0 = max(0, u - patch)
    u1 = min(w, u + patch + 1)
    v0 = max(0, v - patch)
    v1 = min(h, v + patch + 1)
    roi = depth_m[v0:v1, u0:u1]
    valid = roi[(roi > 0.05) & (roi < 20.0) & np.isfinite(roi)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def depth_in_bbox(depth_m: np.ndarray, xyxy: Iterable[int], patch: int = 3) -> float | None:
    x1, y1, x2, y2 = [int(v) for v in xyxy]
    cx = (x1 + x2) // 2
    cy = (y1 + y2) // 2
    d = depth_at_pixel(depth_m, cx, cy, patch=patch)
    if d is not None:
        return d
    # 中心无效时在框内采样
    samples: list[float] = []
    for u in np.linspace(x1, x2, num=5, dtype=int):
        for v in np.linspace(y1, y2, num=5, dtype=int):
            dv = depth_at_pixel(depth_m, int(u), int(v), patch=2)
            if dv is not None:
                samples.append(dv)
    if not samples:
        return None
    return float(np.median(samples))


def bearing_rad(u: float, fx: float, cx: float) -> float:
    """水平方位角（弧度）：光轴为 0，向左为正（相机坐标系）。"""
    return math.atan2(float(u - cx), float(fx))


def range_bearing_from_box(
    xyxy: Iterable[int],
    depth_m: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> tuple[float | None, float | None, float | None]:
    x1, y1, x2, y2 = [int(v) for v in xyxy]
    u = (x1 + x2) / 2.0
    v = (y1 + y2) / 2.0
    z = depth_in_bbox(depth_m, (x1, y1, x2, y2))
    if z is None:
        return None, None, None
    alpha = bearing_rad(u, fx, cx)
    # 相机坐标系下横向距离（可选）
    x_cam = (u - cx) * z / fx
    return z, alpha, x_cam


def bbox_width_m(xyxy: Iterable[int], depth_m: float, fx: float) -> float | None:
    """由框像素宽 + 深度反推目标表观宽度（米）。"""
    x1, _, x2, _ = [int(v) for v in xyxy]
    if fx <= 1e-6 or depth_m is None or depth_m <= 0.05:
        return None
    return abs(float(x2 - x1)) * float(depth_m) / float(fx)


def size_gate_ok(
    xyxy: Iterable[int],
    depth_m: float,
    fx: float,
    expected_width_m: float,
    tol_ratio: float = 0.55,
) -> bool:
    """表观宽度相对期望尺寸偏差过大则判误检（论文尺寸校验思路）。"""
    if expected_width_m <= 0.05:
        return True
    w = bbox_width_m(xyxy, depth_m, fx)
    if w is None:
        return False
    lo = expected_width_m * (1.0 - tol_ratio)
    hi = expected_width_m * (1.0 + tol_ratio)
    return lo <= w <= hi


def depth_image_to_meters(depth_msg, bridge) -> np.ndarray:
    import cv2

    if depth_msg.encoding in ("16UC1", "mono16"):
        raw = bridge.imgmsg_to_cv2(depth_msg, desired_encoding="16UC1")
        return raw.astype(np.float32) / 1000.0
    if depth_msg.encoding == "32FC1":
        return bridge.imgmsg_to_cv2(depth_msg, desired_encoding="32FC1")
    arr = bridge.imgmsg_to_cv2(depth_msg)
    return arr.astype(np.float32) / 1000.0
