# relative_ekf — 从机相对位置 EKF

目录（车上）：`/home/cotek/instruct-9407/relative_ekf/`

状态 `[px, py, vx, vy, psi]`：头机在从机 `base_link` 下的平面位置（x 前、y 左）、相对地面速度（表达在从机车体）、相对航向 \(\psi=\theta_L-\theta_F\)。

## 预测 vs 更新

| 步骤 | 用什么 | 做什么 |
|------|--------|--------|
| **预测** | 从机 IMU（时钟）+ 头机 IMU + 两车 odom 速度 | 把相对位置按两车刚体运动往前推 |
| **更新** | 相机距离/方位、UWB 距离 | 修正相对位置 \((p_x,p_y)\) |

离散预测（一拍）：

```text
u = p − Δp_F + R(ψ) Δp_L
p ← R(−Δθ_F) u
ψ ← ψ + Δθ_L − Δθ_F
```

- 平移：优先头机/从机 odom 的车体增量（或 `v·dt`）。无头机平移时用状态速度 CV。
- 转动：优先 IMU 陀螺。头机 IMU 默认 `leader_imu_frame:=base`，从机相机 IMU 默认 `optical`。

```text
/camera/imu + /leader/imu + /leader/odom  ──► 预测
/yolo_detect/robot/distance               ─┐
/yolo_detect/robot/bearing                ─┼► 更新相对位置
/uwb/distance                             ─┘
                                            ▼
                                  /relative_ekf/pose
```

相机 `distance_m` 是光轴深度，进滤波前换成斜距 `r = depth / cos(bearing)`。

## 相机 IMU

车上是 RealSense **D435i**。要在 RealSense 启动时打开 IMU：

```bash
roslaunch realsense2_camera rs_camera.launch \
  align_depth:=true \
  enable_gyro:=true \
  enable_accel:=true \
  unite_imu_method:=linear_interpolation
```

`yolo_detect/start_all.sh` 已带这些参数。光学系 → `base_link`：偏航 ≈ `-gyro.y`。

## 启动

头机 IMU / odom 需要桥到从机（或 remap）：

```bash
export LEADER_IMU_TOPIC=/leader/imu
export LEADER_ODOM_TOPIC=/leader/odom
# 可选从机里程计：export EGO_ODOM_TOPIC=/odom
bash ~/instruct-9407/yolo-detect/start_all.sh
bash ~/instruct-9407/relative_ekf/start.sh
```

```bash
rostopic echo /relative_ekf/debug -n1
```

`age_s.imu` / `leader_imu` 为 `-1` 说明那路还没来。没有 IMU 时用头机 odom 位姿增量兜底。

无真机：`bash ~/instruct-9407/relative_ekf/start_sim.sh`

## Windows

```bat
cd D:\onedrive\SUSTech\project\CC-project\logisticsTrolley
code\scripts\deploy_relative_ekf.bat
python code\robot\relative_ekf\test_ekf.py
```

话题见 [TOPICS.md](TOPICS.md)。
