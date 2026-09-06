#!/usr/bin/env python3
"""无 ROS 自检：事件触发 + 尺寸门控 + 跟踪 IoU。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(_HERE := Path(__file__).resolve().parent))
sys.path.insert(0, str(_ROOT / "formation_control"))
sys.path.insert(0, str(_ROOT / "yolo_detect"))
sys.path.insert(0, str(_ROOT / "yolo-detect"))  # 车上目录名
sys.path.insert(0, str(_ROOT / "relative_ekf"))

from event_trigger import EventTrigger, EventTriggerConfig  # noqa: E402
from geometry import size_gate_ok  # noqa: E402
from tracker import MultiClassTracker, iou_xyxy  # noqa: E402
from ekf import EkfConfig, RelativeEKF  # noqa: E402


def _check(name: str, cond: bool, detail: str = "") -> None:
    if not cond:
        raise AssertionError(f"{name} 失败 {detail}")
    print(f"  OK  {name}")


def test_iou_and_track() -> None:
    _check("iou 自身", abs(iou_xyxy([0, 0, 10, 10], [0, 0, 10, 10]) - 1.0) < 1e-9)
    tr = MultiClassTracker(max_miss=3)
    d0 = {
        "class_name": "robot",
        "score": 0.9,
        "xyxy": [100, 100, 200, 200],
        "distance_m": 2.0,
        "bearing_rad": 0.1,
        "bearing_deg": 5.7,
        "x_cam_m": 0.2,
    }
    t1 = tr.update("robot", [d0])
    _check("首帧检测建轨", t1 is not None and t1.source == "detect")
    t2 = tr.update("robot", [])
    _check("丢检保持", t2 is not None and t2.source == "track" and t2.miss == 1)
    for _ in range(5):
        tr.update("robot", [])
    _check("超过 max_miss 清除", tr.update("robot", []) is None)


def test_size_gate() -> None:
    # fx=600, depth=2, 期望宽 0.55 → 像素宽 ≈ 0.55*600/2 = 165
    ok = size_gate_ok([0, 0, 165, 100], 2.0, 600.0, 0.55, 0.55)
    _check("尺寸接近期望通过", ok)
    bad = size_gate_ok([0, 0, 40, 100], 2.0, 600.0, 0.55, 0.55)
    _check("尺寸过小拒绝", not bad)


def test_event_trigger() -> None:
    et = EventTrigger(EventTriggerConfig(pos_eps_m=0.1, max_period_s=1.0, min_period_s=0.0))
    _check("首次必发", et.should_transmit(0, 0, 0, 0.0, now=0.0))
    _check("未超阈值不发", not et.should_transmit(0.02, 0.0, 0, 0.01, now=0.1))
    _check("位移超阈值发", et.should_transmit(0.2, 0.0, 0, 0.01, now=0.2))
    _check("超时必发", et.should_transmit(0.2, 0.0, 0, 0.01, now=1.3))


def test_adaptive_ekf() -> None:
    ekf = RelativeEKF(EkfConfig(adaptive=True, adapt_alpha=0.3, gate_cam=9.21, sigma_cam_r=0.05))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.P = np.diag([0.01, 0.01, 0.1, 0.1, 0.1])
    s0 = ekf.r_scale_cam
    ok = ekf.update_camera(20.0, 1.0)
    _check("离谱量测拒绝", not ok)
    _check("拒绝后 R 放大", ekf.r_scale_cam > s0, f"{s0}->{ekf.r_scale_cam}")


def test_formation_law() -> None:
    from controller import ControlGains, FormationLaw, slot_from_name, slot_xy

    x, y = slot_xy(1.5, -25.0)
    _check("117 des_x", abs(x - 1.5 * math.cos(math.radians(25))) < 1e-9)
    _check("117 des_y 右前", y < 0 and abs(y + 1.5 * math.sin(math.radians(25))) < 1e-9)
    xl, yl, b, name = slot_from_name("left")
    _check("slot left", name == "left" and b == -25.0)
    xr, yr, _, _ = slot_from_name("right", 1.5)
    gap = abs(yl - yr)
    _check("117-118 间距约 1.27m", abs(gap - 2 * 1.5 * math.sin(math.radians(25))) < 1e-6, f"{gap:.3f}")

    law = FormationLaw(x, y, ControlGains(a_max=0.35, alpha_max=1.0, v_max=0.5))
    out0 = law.compute(x, y, 0.0, 0.30, dt=1.0)
    _check("槽位上跟头车速", abs(out0.v_ff - 0.30) < 1e-6 and abs(out0.v_raw - 0.30) < 0.02)

    law.reset()
    behind = law.compute(x + 0.4, y, 0.0, 0.30, dt=1.0)
    _check("落后则比前馈更快", behind.v_raw > 0.30 + 0.15)

    law.reset()
    close = law.compute(x - 0.4, y, 0.0, 0.30, dt=1.0)
    _check("过近则比前馈更慢", close.v_raw < 0.30)

    law.reset()
    parked = law.compute(x, y + 0.3, 0.0, 0.0, dt=1.0)
    _check("头机停着时不因角度原地转", parked.v_raw <= 0.02 and abs(parked.w_raw) < 1e-9)

    law.reset()
    left = law.compute(x, y + 0.3, 0.0, 0.30, dt=1.0)
    _check("头机在走则允许转", left.w_raw > 0.1)

    law.reset()
    # 过近会把从机 v 裁到 0，但头机仍在走（走圆也一样）→ 仍要能转
    crawl = law.compute(x - 0.8, y + 0.3, 0.0, 0.30, dt=1.0)
    _check("从机 v 很小仍允许 ω", crawl.v_raw <= 0.02 and crawl.w_raw > 0.1)

    law.reset()
    s1 = law.compute(x, y, 0.0, 0.4, dt=0.05)
    _check("限斜率不会一步拉满", s1.v < 0.15, f"v={s1.v:.3f}")


def test_peer_stop() -> None:
    from peer_stop import PeerStop, PeerStopConfig, TRACER_MINI_WIDTH_M

    _check("Tracer Mini 车宽 416mm", abs(TRACER_MINI_WIDTH_M - 0.416) < 1e-9)
    cfg = PeerStopConfig(enter_n=5, exit_n=8, ema_alpha=1.0, jump_m=5.0, stale_s=0.5)
    ps = PeerStop(cfg)
    stop_m = 1.5 * 0.416
    _check("停距约 0.624m", abs(ps.stop_m - stop_m) < 1e-9)

    st = None
    for i in range(10):
        st = ps.update([(0, 0.40)], now=i * 0.05)
    _check("只到头机不停", st is not None and not st.blocked)

    ps.reset()
    st = ps.update([(2, 0.40)], now=0.0)
    _check("单帧过近不停", not st.blocked)

    for i in range(1, 8):
        st = ps.update([(2, 0.40)], now=i * 0.05)
    _check("连帧过近才停", st.blocked and st.reason_id == 2)

    for i in range(8, 12):
        st = ps.update([(2, 0.70)], now=i * 0.05)
    _check("刚过停线仍滞回", st.blocked)

    for i in range(12, 30):
        st = ps.update([(2, 1.20)], now=i * 0.05)
    _check("拉开后解除", not st.blocked)

    jump = PeerStop(PeerStopConfig(enter_n=3, ema_alpha=1.0, jump_m=0.5, stale_s=0.5))
    jump.update([(2, 1.50)], now=0.0)
    st = jump.update([(2, 0.30)], now=0.05)
    _check("远距离单帧塌缩当野值", not st.blocked)

    ps.reset()
    for i in range(8):
        st = ps.update([(2, 0.40)], now=i * 0.05)
    _check("过近已锁", st.blocked)
    st = ps.update([], now=8 * 0.05 + 0.6)
    _check("UWB 丢失超时解除", not st.blocked)


def main() -> int:
    print("方案提纲 本地自检")
    for fn in (
        test_iou_and_track,
        test_size_gate,
        test_event_trigger,
        test_adaptive_ekf,
        test_formation_law,
        test_peer_stop,
    ):
        print(f"\n[{fn.__name__}]")
        fn()
    print("\n全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
