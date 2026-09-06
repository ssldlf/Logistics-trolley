#!/usr/bin/env python3
"""相对 EKF 无 ROS 自检：运动学、相机/UWB 更新、去偏转换。"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ekf import (  # noqa: E402
    EkfConfig,
    RelativeEKF,
    cartesian_cam_to_polar,
    depth_bearing_to_polar,
    imu_optical_to_base,
    polar_to_cartesian_debiased,
)


def _check(name: str, cond: bool, detail: str = "") -> None:
    if not cond:
        raise AssertionError(f"{name} 失败 {detail}")
    print(f"  OK  {name}")


def test_depth_to_polar() -> None:
    r, th = cartesian_cam_to_polar(2.0, 0.0)
    _check("正前方斜距", abs(r - 2.0) < 1e-9 and abs(th) < 1e-9)
    r, th = cartesian_cam_to_polar(2.0, 2.0)
    _check("左前 45°", abs(r - math.sqrt(8.0)) < 1e-9 and abs(th - math.pi / 4) < 1e-9)
    r2, th2 = depth_bearing_to_polar(2.0, math.pi / 4)
    _check("深度+方位 → 斜距", abs(r2 - r) < 1e-9)


def test_debiased_short_range() -> None:
    r, th = 2.0, math.radians(10.0)
    x, y, Rc = polar_to_cartesian_debiased(r, th, 0.1, math.radians(3.0))
    x0, y0 = r * math.cos(th), r * math.sin(th)
    _check("近距偏置很小", abs(x - x0) < 0.01 and abs(y - y0) < 0.01)
    _check("协方差正定", float(np.linalg.det(Rc)) > 0.0)
    w = np.linalg.eigvalsh(Rc)
    _check("特征值正", float(np.min(w)) > 0.0)


def test_target_odom_moves_away() -> None:
    """目标相对地面前进 0.5 m（两车朝向相同），相对 x 应增大约 0.5。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.05, camera_model="ekf"))
    ekf.init_from_cartesian(3.0, 0.2, 0.01, 0.01)
    ekf.predict_target(dt=0.5, dx=0.5, dy=0.0, dtheta=0.0)
    px, py = ekf.position()
    _check("目标前进后相对 x 变大", abs(px - 3.5) < 0.05, f"px={px}")
    _check("横向几乎不变", abs(py - 0.2) < 0.05, f"py={py}")


def test_target_spin_keeps_position() -> None:
    """目标原地转向：点目标的相对位置不变。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.predict_target(dt=0.2, dx=0.0, dy=0.0, dtheta=math.pi / 2)
    px, py = ekf.position()
    _check("目标原地转后 x 仍约 2", abs(px - 2.0) < 0.05, f"px={px}")
    _check("目标原地转后 y 仍约 0", abs(py) < 0.05, f"py={py}")


def test_imu_yaw_rotates_relative() -> None:
    """本车左转 90°，原先正前方的点应跑到右侧（y 负）。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.predict_imu(0.2, (math.pi / 2) / 0.2)
    px, py = ekf.position()
    _check("本车左转 90° 后 x≈0", abs(px) < 0.15, f"px={px}")
    _check("本车左转 90° 后 y≈-2", abs(py + 2.0) < 0.15, f"py={py}")


def test_imu_optical_to_base() -> None:
    oz, ax, ay = imu_optical_to_base(0.0, -1.0, 0.0, 0.0, 9.81, 0.0)
    _check("光学 -gy 为本车左转", abs(oz - 1.0) < 1e-9, f"oz={oz}")
    _check("静止水平加速度≈0", abs(ax) < 1e-9 and abs(ay) < 1e-9, f"{ax},{ay}")


def test_ego_odom_compensates() -> None:
    """本车前进 0.5 m、目标静止：相对 x 减少约 0.5。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.05))
    ekf.init_from_cartesian(3.0, 0.2, 0.01, 0.01)
    ekf.predict_ego(dt=0.5, dx=0.5, dy=0.0, dtheta=0.0)
    px, py = ekf.position()
    _check("本车前进后相对 x 变小", abs(px - 2.5) < 0.05, f"px={px}")
    _check("横向几乎不变", abs(py - 0.2) < 0.05, f"py={py}")


def test_camera_update_pulls() -> None:
    ekf = RelativeEKF(EkfConfig(sigma_cam_r=0.05, sigma_cam_th=math.radians(2), camera_model="ekf"))
    ekf.init_from_cartesian(4.0, 0.0, 1.0, 1.0)
    r, th = 2.0, 0.0
    ok = ekf.update_camera(r, th)
    px, py = ekf.position()
    _check("相机更新成功", ok)
    _check("估计被拉向 2 m", abs(px - 2.0) < 0.4, f"px={px}")
    _check("横向接近 0", abs(py) < 0.3, f"py={py}")


def test_converted_update() -> None:
    ekf = RelativeEKF(EkfConfig(camera_model="converted", sigma_cam_r=0.05, sigma_cam_th=math.radians(2)))
    ekf.init_from_cartesian(4.0, 0.5, 1.0, 1.0)
    ok = ekf.update_camera(2.0, 0.0)
    px, py = ekf.position()
    _check("转换量测更新成功", ok)
    _check("converted 拉向正前方 2 m", abs(px - 2.0) < 0.5 and abs(py) < 0.4, f"{px},{py}")


def test_uwb_range_only() -> None:
    ekf = RelativeEKF(EkfConfig(sigma_uwb=0.05))
    ekf.init_from_cartesian(3.0, 0.0, 0.5, 0.5)
    ok = ekf.update_uwb(2.0)
    px, py = ekf.position()
    r = math.hypot(px, py)
    _check("UWB 更新成功", ok)
    _check("距离被拉近", r < 2.8, f"r={r}")


def test_gate_rejects_outlier() -> None:
    ekf = RelativeEKF(EkfConfig(sigma_cam_r=0.05, sigma_cam_th=math.radians(1), gate_cam=9.21, adaptive=False))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    # 把协方差压小后再喂离谱量测
    ekf.P = np.diag([0.01, 0.01, 0.1, 0.1, 0.1])
    ok = ekf.update_camera(20.0, 1.0)
    _check("离谱相机量测被门限拒绝", not ok)


def test_adaptive_inflates_on_reject() -> None:
    ekf = RelativeEKF(
        EkfConfig(
            sigma_cam_r=0.05,
            sigma_cam_th=math.radians(1),
            gate_cam=9.21,
            adaptive=True,
            adapt_alpha=0.4,
        )
    )
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.P = np.diag([0.01, 0.01, 0.1, 0.1, 0.1])
    s0 = ekf.r_scale_cam
    ekf.update_camera(20.0, 1.0)
    _check("自适应：拒绝后放大 cam R", ekf.r_scale_cam > s0, f"{s0}->{ekf.r_scale_cam}")


def test_cam_yaw_rotates_converted_cov() -> None:
    cfg = EkfConfig(camera_model="converted", cam_yaw=math.pi / 2, cam_x=0.0, cam_y=0.0)
    ekf = RelativeEKF(cfg)
    ekf.init_from_polar(2.0, 0.0)
    px, py = ekf.position()
    _check("相机 yaw=90° 时正前方落到 +y", abs(px) < 0.15 and abs(py - 2.0) < 0.15, f"{px},{py}")


def test_fusion_imu_camera_uwb() -> None:
    """本车静止（IMU 角速度 0）、目标缓动：相机 + UWB + IMU 预测。"""
    rng = np.random.default_rng(1)
    ekf = RelativeEKF(
        EkfConfig(
            sigma_acc=0.4,
            sigma_cam_r=0.10,
            sigma_cam_th=math.radians(3.0),
            sigma_uwb=0.08,
            camera_model="ekf",
            cam_x=0.0,
            cam_y=0.0,
        )
    )
    tx, ty = 4.0, 0.5
    dt = 0.05
    v = 0.25
    last_true = (tx, ty)
    for k in range(80):
        if k == 0:
            ekf.init_from_cartesian(tx + 0.3, ty - 0.15, 0.3, 0.3)
        else:
            ekf.predict_imu(dt, 0.0)
            tx += v * dt
            last_true = (tx, ty)
        cpx, cpy = last_true
        if k % 2 == 0:
            r = math.hypot(cpx, cpy) + rng.normal(0.0, 0.08)
            th = math.atan2(cpy, cpx) + rng.normal(0.0, math.radians(2.0))
            ekf.update_camera(max(r, 0.2), th)
        if k % 2 == 0:
            ekf.update_uwb(max(math.hypot(cpx, cpy) + rng.normal(0.0, 0.05), 0.2))
    est = ekf.position()
    err = math.hypot(est[0] - last_true[0], est[1] - last_true[1])
    _check("IMU+相机+UWB 误差 < 0.45 m", err < 0.45, f"est={est} true={last_true} err={err:.3f}")


def test_predict_relative_both() -> None:
    """从机前进 0.2、头机前进 0.5，psi=0 → px 净增 0.3。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01))
    ekf.init_from_cartesian(3.0, 0.0, 0.01, 0.01)
    ekf.predict_relative(0.1, dx_f=0.2, dy_f=0.0, dth_f=0.0, dx_l=0.5, dy_l=0.0, dth_l=0.0)
    px, py = ekf.position()
    _check("相对 x≈3.3", abs(px - 3.3) < 0.05, f"px={px}")
    _check("相对 y≈0", abs(py) < 0.05, f"py={py}")


def test_leader_disp_rotated_by_psi() -> None:
    """psi=90° 时头机车体前进变成从机 +y。"""
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.x[4] = math.pi / 2
    ekf.predict_relative(0.1, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0)
    px, py = ekf.position()
    _check("psi=90° 头机前进落到 +y", abs(px - 2.0) < 0.08 and abs(py - 0.5) < 0.08, f"{px},{py}")


def test_camera_uwb_update_relative() -> None:
    ekf = RelativeEKF(EkfConfig(sigma_cam_r=0.05, sigma_cam_th=math.radians(2), sigma_uwb=0.05, cam_x=0, cam_y=0))
    ekf.init_from_cartesian(4.0, 0.4, 0.8, 0.8)
    ok1 = ekf.update_camera(2.0, 0.0)
    ok2 = ekf.update_uwb(2.05)
    px, py = ekf.position()
    r = math.hypot(px, py)
    _check("相机+UWB 都成功", ok1 and ok2)
    _check("相对距离被拉到 ~2 m", abs(r - 2.0) < 0.35, f"r={r} p={px},{py}")


def test_target_odom_only() -> None:
    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01))
    ekf.init_from_cartesian(3.0, 0.4, 0.01, 0.01)
    for _ in range(10):
        ekf.predict_target(0.1, 0.2, 0.0, 0.0)
    px, py = ekf.position()
    _check("仅目标 odom 前进 2 m 后相对 x≈5", abs(px - 5.0) < 0.08, f"px={px}")
    _check("仅目标 odom 横向保持", abs(py - 0.4) < 0.08, f"py={py}")


def test_predict_caps_odom_spike() -> None:
    from ekf import clip_finite, sanitize_increment

    z, hit = clip_finite(12.0, 4.0)
    _check("陀螺尖峰限幅", hit and abs(z - 4.0) < 1e-9)
    dx, dy, dth, rej = sanitize_increment(10.0, 0.0, 0.0, 0.6, 0.8)
    _check("odom 10m 跳变整拍丢", rej and dx == 0.0)
    _, _, _, rej_th = sanitize_increment(0.0, 0.0, 6.0, 0.6, 2.0)
    _check("单拍转 6 rad 丢掉", rej_th)

    ekf = RelativeEKF(EkfConfig(sigma_acc=0.01, max_odom_step=0.6, max_dtheta_step=0.8))
    ekf.init_from_cartesian(2.0, 0.0, 0.01, 0.01)
    ekf.predict_relative(0.05, dx_f=0.0, dy_f=0.0, dth_f=0.0, dx_l=8.0, dy_l=0.0, dth_l=0.0)
    px, py = ekf.position()
    _check("炸机增量不推进位置", abs(px - 2.0) < 0.05, f"px={px}")
    _check("标记 last_pred_capped", ekf.last_pred_capped)


def main() -> int:
    print("relative_ekf 自检")
    tests = [
        test_depth_to_polar,
        test_debiased_short_range,
        test_target_odom_moves_away,
        test_target_spin_keeps_position,
        test_imu_yaw_rotates_relative,
        test_imu_optical_to_base,
        test_ego_odom_compensates,
        test_camera_update_pulls,
        test_converted_update,
        test_uwb_range_only,
        test_gate_rejects_outlier,
        test_adaptive_inflates_on_reject,
        test_cam_yaw_rotates_converted_cov,
        test_fusion_imu_camera_uwb,
        test_predict_relative_both,
        test_leader_disp_rotated_by_psi,
        test_camera_uwb_update_relative,
        test_target_odom_only,
        test_predict_caps_odom_spike,
    ]
    for fn in tests:
        print(f"\n[{fn.__name__}]")
        fn()
    print("\n全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
