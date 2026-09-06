# yolo_detect — 车上视觉测距

目录：`/home/cotek/instruct-9407/yolo-detect/`

## 功能

- YOLO `best.pt` 检测 **robot**（可改类别）
- 订阅 RealSense **RGB + 对齐深度**
- 输出目标 **距离（m）** 与 **水平方位角（rad/deg）**
- ROS 话题发布

## 话题

完整说明（字段、公式、何时有数据、查询命令）见 **[TOPICS.md](TOPICS.md)**。

| 话题 | 类型 | 说明 |
|------|------|------|
| `/yolo_detect/detections` | `std_msgs/String` | JSON，每帧都发；距离+角度在一起 |
| `/yolo_detect/robot/distance` | `std_msgs/Float32` | 最近 robot 距离 (m)，检到才发 |
| `/yolo_detect/robot/bearing` | `std_msgs/Float32` | 方位角 (rad)，光轴为 0，左正 |
| `/yolo_detect/robot/bearing_deg` | `std_msgs/Float32` | 同上（度） |
| `/yolo_detect/robot/point` | `geometry_msgs/PointStamped` | x=横向, z=距离 (m) |
| `/yolo_detect/debug_image` | `sensor_msgs/Image` | 可视化（有订阅才发） |

## 启动

```bash
ssh cotek@10.1.1.117
cd ~/instruct-9407/yolo-detect

pip3 install --user -r requirements.txt
sudo apt-get install -y ros-noetic-cv-bridge 2>/dev/null || true

# 一键：RealSense + 检测
bash start_all.sh

# 或分步（相对定位还要 IMU）
roslaunch realsense2_camera rs_camera.launch align_depth:=true enable_gyro:=true enable_accel:=true unite_imu_method:=linear_interpolation
bash start.sh
```

## 验证

```bash
rostopic echo /yolo_detect/robot/distance -n1
rostopic echo /yolo_detect/robot/bearing_deg -n1
rostopic echo /yolo_detect/detections -n1
rostopic hz /yolo_detect/detections
```

## 参数（环境变量）

| 变量 | 默认 |
|------|------|
| `YOLO_DETECT_ROOT` | `~/instruct-9407/yolo-detect` |
| `YOLO_MODEL` | `$ROOT/best.pt` |
| `YOLO_CONF` | `0.55` |
| `YOLO_ROBOT_WIDTH_M` | `0.25` |
| `YOLO_TARGET_CLASS` | `robot` |
| `YOLO_DEVICE` | `cpu` |

## 几何说明

- 距离：检测框中心附近深度中值（米）
- 方位角：`atan2((u-cx), fx)`，相机水平面内相对光轴偏角
- 深度话题默认：`/camera/aligned_depth_to_color/image_raw`（需 `align_depth:=true`）

## Windows 部署

```bat
cd D:\onedrive\SUSTech\project\CC-project\logisticsTrolley
code\scripts\deploy_yolo_detect.bat
```
