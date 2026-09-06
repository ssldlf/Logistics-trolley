"""从机相对位置 EKF。

状态 [px, py, vx, vy, psi]
  px, py — 头机在从机 base_link 下的位置（x 前 y 左）
  vx, vy — 头机相对地面的速度，表达在当前从机车体
  psi    — 相对航向 θ_L − θ_F

预测（离散）：
  u = p − Δp_F + R(psi) Δp_L
  p ← R(−Δθ_F) u
  v ← R(−Δθ_F) v
  psi ← psi + Δθ_L − Δθ_F
更新：相机 (r, θ)、UWB 距离。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

N = 5  # 状态维
State = np.ndarray
Cov = np.ndarray


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clip_finite(x: float, lim: float) -> tuple[float, bool]:
    """返回 (限幅后, 是否改过)。非有限值当 0。"""
    if not math.isfinite(x):
        return 0.0, True
    c = max(-lim, min(lim, float(x)))
    return c, c != float(x)


def sanitize_increment(
    dx: float,
    dy: float,
    dth: float,
    max_step: float,
    max_dth: float,
) -> tuple[float, float, float, bool]:
    """单拍增量过大则整拍丢掉（不当方向限幅），避免 10 m 跳变成 0.6 m 假运动。"""
    if not (math.isfinite(dx) and math.isfinite(dy) and math.isfinite(dth)):
        return 0.0, 0.0, 0.0, True
    if math.hypot(dx, dy) > max_step or abs(dth) > max_dth:
        return 0.0, 0.0, 0.0, True
    return float(dx), float(dy), float(dth), False


@dataclass
class EkfConfig:
    # 相机：深度噪声(m)、方位角噪声(rad)
    sigma_cam_r: float = 0.12
    sigma_cam_th: float = math.radians(3.0)
    # UWB 距离噪声(m)
    sigma_uwb: float = 0.10
    # 目标加速度过程噪声 (m/s^2)，给领航车机动留余量
    sigma_acc: float = 0.8
    # IMU（本车）
    sigma_gyro: float = math.radians(1.0)  # 偏航角速度噪声 (rad/s)
    sigma_acc_ego: float = 0.6  # 本车水平加速度噪声 (m/s^2)
    sigma_odom_xy: float = 0.02
    sigma_odom_yaw: float = math.radians(1.0)
    sigma_odom_v: float = 0.20
    gate_vel: float = 9.21
    # 传感器在 base_link 下的安装（米 / 弧度）
    cam_x: float = 0.10
    cam_y: float = 0.0
    cam_yaw: float = 0.0
    uwb_x: float = 0.0
    uwb_y: float = 0.0
    # 新息门限（卡方，约 99%）
    gate_cam: float = 9.21  # 2 自由度
    gate_uwb: float = 6.63  # 1 自由度
    camera_model: str = "ekf"  # "ekf" | "converted"
    sigma_psi: float = math.radians(8.0)
    # 自适应观测噪声：按 NIS 缩放 R，应对干扰/噪声变化
    adaptive: bool = True
    adapt_alpha: float = 0.08
    adapt_scale_min: float = 0.5
    adapt_scale_max: float = 8.0
    adapt_nis_target_cam: float = 2.0  # 2DoF 期望 NIS≈2
    adapt_nis_target_uwb: float = 1.0
    # 预测硬限幅（偏松，只挡炸机）
    max_gyro_z: float = 4.0  # rad/s
    max_odom_v: float = 2.5  # m/s
    max_odom_step: float = 0.60  # 单拍平移
    max_dtheta_step: float = 2.0  # 单拍转角 rad（约 115°，挡整圈乱跳）


class RelativeEKF:
    def __init__(self, cfg: Optional[EkfConfig] = None) -> None:
        self.cfg = cfg or EkfConfig()
        self.x: Optional[State] = None
        self.P: Optional[Cov] = None
        self.initialized = False
        self.r_scale_cam = 1.0
        self.r_scale_uwb = 1.0
        self.last_nis_cam: Optional[float] = None
        self.last_nis_uwb: Optional[float] = None
        self.last_pred_capped: bool = False

    def reset(self) -> None:
        self.x = None
        self.P = None
        self.initialized = False
        self.r_scale_cam = 1.0
        self.r_scale_uwb = 1.0
        self.last_nis_cam = None
        self.last_nis_uwb = None
        self.last_pred_capped = False

    # ------------------------------------------------------------------ init
    def init_from_cartesian(self, px: float, py: float, rxx: float, ryy: float, rxy: float = 0.0) -> None:
        psi0 = math.radians(25.0) ** 2
        self.x = np.array([px, py, 0.0, 0.0, 0.0], dtype=float)
        self.P = np.diag([max(rxx, 1e-4), max(ryy, 1e-4), 1.0, 1.0, psi0])
        self.P[0, 1] = self.P[1, 0] = rxy
        self.initialized = True

    def init_from_polar(self, r: float, theta: float) -> None:
        px, py, Rc = polar_to_cartesian_debiased(
            r, theta, self.cfg.sigma_cam_r, self.cfg.sigma_cam_th
        )
        px_b, py_b = self._cam_to_base(px, py)
        Rc_b = self._cam_cov_to_base(Rc)
        self.init_from_cartesian(
            px_b, py_b, float(Rc_b[0, 0]), float(Rc_b[1, 1]), float(Rc_b[0, 1])
        )

    def init_from_uwb_ahead(self, r: float) -> None:
        """只有 UWB、没有角度时，假定目标在正前方，横向方差放大。"""
        r = max(float(r), 0.05)
        sx = self.cfg.sigma_uwb ** 2
        sy = max((0.5 * r) ** 2, 0.25)
        self.init_from_cartesian(r + self.cfg.uwb_x, self.cfg.uwb_y, sx, sy)

    # ------------------------------------------------------------------ predict
    def _acc_q(self, dt: float) -> np.ndarray:
        q = self.cfg.sigma_acc ** 2
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        Q = np.zeros((N, N))
        Qv = q * np.array(
            [
                [dt4 / 4.0, 0.0, dt3 / 2.0, 0.0],
                [0.0, dt4 / 4.0, 0.0, dt3 / 2.0],
                [dt3 / 2.0, 0.0, dt2, 0.0],
                [0.0, dt3 / 2.0, 0.0, dt2],
            ],
            dtype=float,
        )
        Q[:4, :4] = Qv
        Q[4, 4] = (self.cfg.sigma_psi ** 2) * max(dt, 1e-6)
        return Q

    def predict_relative(
        self,
        dt: float,
        dx_f: float = 0.0,
        dy_f: float = 0.0,
        dth_f: float = 0.0,
        dx_l: float = 0.0,
        dy_l: float = 0.0,
        dth_l: float = 0.0,
    ) -> None:
        """从机增量 (Δp_F, Δθ_F) + 头机增量 (Δp_L, Δθ_L)。

        u = p − Δp_F + R(psi) Δp_L
        若头机平移接近 0，则用状态速度外推 R 后的 [vx,vy] dt。
        p ← R(−Δθ_F) u ， v 同样旋转，psi ← psi + Δθ_L − Δθ_F。
        """
        if not self.initialized or self.x is None or self.P is None:
            return
        dt = float(np.clip(dt, 0.0, 0.25))
        dx_f, dy_f, dth_f, rej_f = sanitize_increment(
            dx_f, dy_f, dth_f, self.cfg.max_odom_step, self.cfg.max_dtheta_step
        )
        dx_l, dy_l, dth_l, rej_l = sanitize_increment(
            dx_l, dy_l, dth_l, self.cfg.max_odom_step, self.cfg.max_dtheta_step
        )
        self.last_pred_capped = rej_f or rej_l
        if (
            dt <= 1e-6
            and abs(dx_f) + abs(dy_f) + abs(dth_f) + abs(dx_l) + abs(dy_l) + abs(dth_l) < 1e-9
        ):
            return
        px, py, vx, vy, psi = [float(v) for v in self.x]
        cpsi, spsi = math.cos(psi), math.sin(psi)
        lead_x = cpsi * dx_l - spsi * dy_l
        lead_y = spsi * dx_l + cpsi * dy_l
        use_cv = math.hypot(dx_l, dy_l) < 1e-8
        if use_cv:
            lead_x += vx * dt
            lead_y += vy * dt
        u0 = px - dx_f + lead_x
        u1 = py - dy_f + lead_y
        cf, sf = math.cos(dth_f), math.sin(dth_f)
        # R(−Δθ_F): 从机左转后，相对向量在新车体里右转
        px_n = cf * u0 + sf * u1
        py_n = -sf * u0 + cf * u1
        vx_n = cf * vx + sf * vy
        vy_n = -sf * vx + cf * vy
        psi_n = wrap_angle(psi + dth_l - dth_f)
        self.x = np.array([px_n, py_n, vx_n, vy_n, psi_n], dtype=float)

        F = np.eye(N)
        F[0, 0] = cf
        F[0, 1] = sf
        F[1, 0] = -sf
        F[1, 1] = cf
        F[2, 2] = cf
        F[2, 3] = sf
        F[3, 2] = -sf
        F[3, 3] = cf
        if use_cv:
            F[0, 2] = cf * dt
            F[0, 3] = sf * dt
            F[1, 2] = -sf * dt
            F[1, 3] = cf * dt
        # ∂(R(psi) Δp_L) / ∂psi ，再左乘 R(−Δθ_F)
        dldp = np.array([-spsi * dx_l - cpsi * dy_l, cpsi * dx_l - spsi * dy_l])
        F[0, 4] = cf * dldp[0] + sf * dldp[1]
        F[1, 4] = -sf * dldp[0] + cf * dldp[1]

        qo = self.cfg.sigma_odom_xy ** 2 + 0.05 * (dx_f ** 2 + dy_f ** 2 + dx_l ** 2 + dy_l ** 2)
        qg = (self.cfg.sigma_gyro * max(dt, 1e-6)) ** 2
        r = max(math.hypot(px, py), 0.1)
        Q = self._acc_q(dt)
        Q[0, 0] += qo + qg * r * r + (0.05 * abs(dth_f) * r) ** 2
        Q[1, 1] += qo + qg * r * r + (0.05 * abs(dth_f) * r) ** 2
        Q[4, 4] += qg + (self.cfg.sigma_odom_yaw ** 2) * (dth_l ** 2 + dth_f ** 2) * 0.25
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    def predict_target(self, dt: float, dx: float, dy: float, dtheta: float = 0.0) -> None:
        """仅头机 odom 增量。"""
        self.predict_relative(dt, 0.0, 0.0, 0.0, dx, dy, dtheta)

    def predict_target_twist(self, dt: float, v: float, omega: float) -> None:
        dt = float(np.clip(dt, 0.0, 0.25))
        self.predict_relative(dt, 0.0, 0.0, 0.0, v * dt, 0.0, omega * dt)

    def update_target_vel(self, vx: float, vy: float) -> bool:
        """头机车体速度转到从机系后作为速度量测。"""
        if not self.initialized or self.x is None:
            return False
        psi = float(self.x[4])
        c, s = math.cos(psi), math.sin(psi)
        z = np.array([c * vx - s * vy, s * vx + c * vy])
        y = z - self.x[2:4]
        H = np.zeros((2, N))
        H[0, 2] = 1.0
        H[1, 3] = 1.0
        H[0, 4] = -s * vx - c * vy
        H[1, 4] = c * vx - s * vy
        r = self.cfg.sigma_odom_v ** 2
        return self._update(H, y, np.diag([r, r]), self.cfg.gate_vel, sensor="vel")

    def predict_imu(self, dt: float, omega_z: float, dx_ego: float = 0.0, dy_ego: float = 0.0) -> None:
        """仅从机 IMU：Δθ_F = ω dt，可选平移。"""
        dt = float(np.clip(dt, 0.0, 0.25))
        self.predict_relative(dt, dx_ego, dy_ego, float(omega_z) * dt, 0.0, 0.0, 0.0)

    def predict_ego(self, dt: float, dx: float, dy: float, dtheta: float) -> None:
        self.predict_relative(dt, dx, dy, dtheta, 0.0, 0.0, 0.0)

    def predict(self, dt: float, dx: float, dy: float, dtheta: float) -> None:
        self.predict_target(dt, dx, dy, dtheta)

    def predict_twist(self, dt: float, v: float, omega: float) -> None:
        self.predict_target_twist(dt, v, omega)

    # ------------------------------------------------------------------ camera
    def update_camera_polar(self, r_m: float, theta_m: float) -> bool:
        """混合坐标 EKF：量测 [r, θ]，状态直角坐标。"""
        if not self.initialized:
            self.init_from_polar(r_m, theta_m)
            return True
        assert self.x is not None and self.P is not None
        dx, dy = self._base_minus_cam()
        r = math.hypot(dx, dy)
        if r < 0.05:
            return False
        theta = wrap_angle(math.atan2(dy, dx) - self.cfg.cam_yaw)
        z_pred = np.array([r, theta])
        z = np.array([float(r_m), wrap_angle(float(theta_m))])
        y = z - z_pred
        y[1] = wrap_angle(float(y[1]))

        H = np.zeros((2, N))
        H[0, 0] = dx / r
        H[0, 1] = dy / r
        r2 = r * r
        H[1, 0] = -dy / r2
        H[1, 1] = dx / r2
        s = self.r_scale_cam
        R = np.diag(
            [(self.cfg.sigma_cam_r * s) ** 2, (self.cfg.sigma_cam_th * s) ** 2]
        )
        return self._update(H, y, R, self.cfg.gate_cam, sensor="cam")

    def update_camera_converted(self, r_m: float, theta_m: float) -> bool:
        """CMKF-D：极坐标去偏转到直角坐标后线性更新（论文推荐）。"""
        if not self.initialized:
            self.init_from_polar(r_m, theta_m)
            return True
        assert self.x is not None
        sr = self.cfg.sigma_cam_r * self.r_scale_cam
        st = self.cfg.sigma_cam_th * self.r_scale_cam
        xc, yc, Rc = polar_to_cartesian_debiased(r_m, theta_m, sr, st)
        px_m, py_m = self._cam_to_base(xc, yc)
        z = np.array([px_m, py_m])
        z_pred = self.x[:2]
        y = z - z_pred
        H = np.zeros((2, N))
        H[0, 0] = 1.0
        H[1, 1] = 1.0
        return self._update(H, y, self._cam_cov_to_base(Rc), self.cfg.gate_cam, sensor="cam")

    def update_camera(self, r_m: float, theta_m: float) -> bool:
        if self.cfg.camera_model == "converted":
            return self.update_camera_converted(r_m, theta_m)
        return self.update_camera_polar(r_m, theta_m)

    def update_camera_point(self, x_cam: float, z_cam: float) -> bool:
        """相机光学系：x 向左，z 向前（深度）。"""
        r, th = cartesian_cam_to_polar(z_cam, x_cam)
        return self.update_camera(r, th)

    # ------------------------------------------------------------------ uwb
    def update_uwb(self, r_m: float) -> bool:
        r_m = float(r_m)
        if r_m <= 0.02:
            return False
        if not self.initialized:
            self.init_from_uwb_ahead(r_m)
            return True
        assert self.x is not None
        dx = self.x[0] - self.cfg.uwb_x
        dy = self.x[1] - self.cfg.uwb_y
        r = math.hypot(dx, dy)
        if r < 0.05:
            return False
        y = np.array([r_m - r])
        H = np.zeros((1, N))
        H[0, 0] = dx / r
        H[0, 1] = dy / r
        R = np.array([[(self.cfg.sigma_uwb * self.r_scale_uwb) ** 2]])
        return self._update(H, y, R, self.cfg.gate_uwb, sensor="uwb")

    # ------------------------------------------------------------------ query
    def position(self) -> Optional[Tuple[float, float]]:
        if not self.initialized or self.x is None:
            return None
        return float(self.x[0]), float(self.x[1])

    def velocity(self) -> Optional[Tuple[float, float]]:
        if not self.initialized or self.x is None:
            return None
        return float(self.x[2]), float(self.x[3])

    def heading(self) -> Optional[float]:
        if not self.initialized or self.x is None:
            return None
        return float(self.x[4])

    def range_bearing(self) -> Optional[Tuple[float, float]]:
        p = self.position()
        if p is None:
            return None
        px, py = p
        return math.hypot(px, py), math.atan2(py, px)

    def covariance_xy(self) -> Optional[np.ndarray]:
        if not self.initialized or self.P is None:
            return None
        return self.P[:2, :2].copy()

    # ------------------------------------------------------------------ internals
    def _base_minus_cam(self) -> Tuple[float, float]:
        assert self.x is not None
        return float(self.x[0] - self.cfg.cam_x), float(self.x[1] - self.cfg.cam_y)

    def _cam_to_base(self, x_fwd: float, y_left: float) -> Tuple[float, float]:
        cy = math.cos(self.cfg.cam_yaw)
        sy = math.sin(self.cfg.cam_yaw)
        bx = self.cfg.cam_x + cy * x_fwd - sy * y_left
        by = self.cfg.cam_y + sy * x_fwd + cy * y_left
        return bx, by

    def _cam_cov_to_base(self, Rc: np.ndarray) -> np.ndarray:
        """相机系 xy 协方差转到 base_link（平移不影响，只旋 yaw）。"""
        cy = math.cos(self.cfg.cam_yaw)
        sy = math.sin(self.cfg.cam_yaw)
        rot = np.array([[cy, -sy], [sy, cy]], dtype=float)
        rb = rot @ Rc @ rot.T
        return 0.5 * (rb + rb.T)

    def _adapt_scale(self, sensor: str, nis: float, accepted: bool) -> None:
        if not self.cfg.adaptive or sensor not in ("cam", "uwb"):
            return
        a = float(np.clip(self.cfg.adapt_alpha, 0.01, 0.5))
        if sensor == "cam":
            target = self.cfg.adapt_nis_target_cam
            cur = self.r_scale_cam
            self.last_nis_cam = nis
            gate = self.cfg.gate_cam
        else:
            target = self.cfg.adapt_nis_target_uwb
            cur = self.r_scale_uwb
            self.last_nis_uwb = nis
            gate = self.cfg.gate_uwb
        if not accepted:
            ratio = max(nis / max(gate, 1e-6), 1.5)
        else:
            ratio = math.sqrt(max(nis, 1e-6) / max(target, 1e-6))
        nxt = (1.0 - a) * cur + a * (cur * ratio)
        nxt = float(np.clip(nxt, self.cfg.adapt_scale_min, self.cfg.adapt_scale_max))
        if sensor == "cam":
            self.r_scale_cam = nxt
        else:
            self.r_scale_uwb = nxt

    def _update(
        self,
        H: np.ndarray,
        y: np.ndarray,
        R: np.ndarray,
        gate: float,
        sensor: str = "cam",
    ) -> bool:
        assert self.x is not None and self.P is not None
        S = H @ self.P @ H.T + R
        try:
            nis = float((y.reshape(1, -1) @ np.linalg.solve(S, y.reshape(-1, 1))).item())
        except np.linalg.LinAlgError:
            return False
        if nis > gate:
            self._adapt_scale(sensor, nis, accepted=False)
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y).reshape(-1)
        self.x[4] = wrap_angle(float(self.x[4]))
        I = np.eye(N)
        IKH = I - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self._adapt_scale(sensor, nis, accepted=True)
        return True


def cartesian_cam_to_polar(z_fwd: float, x_left: float) -> Tuple[float, float]:
    """光学系 (z 前, x 左) → 极径与方位角（前为 0，左正）。"""
    r = math.hypot(float(z_fwd), float(x_left))
    th = math.atan2(float(x_left), float(z_fwd))
    return r, th


def depth_bearing_to_polar(depth: float, bearing: float) -> Tuple[float, float]:
    """YOLO 的 distance 是光轴深度，不是斜距。"""
    c = math.cos(float(bearing))
    if abs(c) < 0.15:
        r = abs(float(depth))
    else:
        r = abs(float(depth) / c)
    return r, wrap_angle(float(bearing))


def polar_to_cartesian_debiased(
    r: float,
    theta: float,
    sigma_r: float,
    sigma_th: float,
) -> Tuple[float, float, np.ndarray]:
    """Lerro & Bar-Shalom 去偏一致转换（论文式 (12)(13)）。

    近距离、方位角噪声不大时偏置很小；仍按论文公式算，保证协方差不乐观。
    返回相机系下 (x_fwd, y_left) 及 2x2 协方差。
    """
    r = float(r)
    th = float(theta)
    sr2 = float(sigma_r) ** 2
    st2 = float(sigma_th) ** 2
    c = math.cos(th)
    s = math.sin(th)

    # 平均真偏置 μ_a，式 (12)
    # λ = exp(-σθ²) - exp(-σθ²/2)
    lam = math.exp(-st2) - math.exp(-0.5 * st2)
    mx = r * c * lam
    my = r * s * lam
    x = r * c - mx
    y = r * s - my

    # 在量测处计算的平均协方差 R_a，式 (13)
    e2 = math.exp(-2.0 * st2)
    ch = math.cosh(2.0 * st2)
    sh = math.sinh(2.0 * st2)
    ch1 = math.cosh(st2)
    sh1 = math.sinh(st2)
    Rxx = r * r * e2 * (c * c * (ch - ch1) + s * s * (sh - sh1)) + sr2 * e2 * (
        c * c * (2.0 * ch - ch1) + s * s * (2.0 * sh - sh1)
    )
    Ryy = r * r * e2 * (s * s * (ch - ch1) + c * c * (sh - sh1)) + sr2 * e2 * (
        s * s * (2.0 * ch - ch1) + c * c * (2.0 * sh - sh1)
    )
    Rxy = s * c * math.exp(-4.0 * st2) * (sr2 + (r * r + sr2) * (1.0 - math.exp(st2)))

    # 近距离 st2 很小时 (13) 可能因抵消变成负数，退回线性化 (9)
    if Rxx < 1e-8 or Ryy < 1e-8 or not np.isfinite([Rxx, Ryy, Rxy]).all():
        Rxx = r * r * st2 * s * s + sr2 * c * c
        Ryy = r * r * st2 * c * c + sr2 * s * s
        Rxy = (sr2 - r * r * st2) * s * c

    Rc = np.array([[Rxx, Rxy], [Rxy, Ryy]], dtype=float)
    Rc = 0.5 * (Rc + Rc.T)
    # 保证正定
    w, v = np.linalg.eigh(Rc)
    w = np.clip(w, 1e-8, None)
    Rc = (v * w) @ v.T
    return x, y, Rc


def imu_optical_to_base(
    gx: float, gy: float, gz: float, ax: float, ay: float, az: float
) -> Tuple[float, float, float]:
    """RealSense IMU 光学系 → base_link 平面量。

    光学系：x 右、y 下、z 前。base_link：x 前、y 左、z 上。
    相机水平朝前时：偏航角速度 = -gy；前向加速度 = az；左向 = -ax。
    静止水平时重力在光学 +y，不会进水平加速度。
    """
    omega_z = -float(gy)
    ax_b = float(az)
    ay_b = -float(ax)
    return omega_z, ax_b, ay_b
