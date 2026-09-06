# yolo_detect 话题速查

节点：`/yolo_detect`  
车上目录：`/home/cotek/instruct-9407/yolo-detect/`  
# imu 失效
启动：`bash start_all.sh`（RealSense `align_depth:=true` + D435i IMU + 本节点）

数据流：

```text
RealSense
  /camera/color/image_raw          ─┐
  /camera/aligned_depth_to_color/  ─┼─► yolo_detect ─► 发布话题（见下表）
  /camera/color/camera_info        ─┘
  /camera/imu 或 gyro/accel          ─► relative_ekf（本车运动）
```

`rostopic list` 只能说明话题已注册。要确认在发数据，用 `rostopic hz` / `rostopic echo`。

---

## 一句话怎么选

| 你想要 | 订这个 |
|--------|--------|
| 距离 + 角度打在一起（含所有框） | `/yolo_detect/detections` |
| 只要最近一台 robot 的距离（米） | `/yolo_detect/robot/distance` |
| 只要角度（度，更好读） | `/yolo_detect/robot/bearing_deg` |
| 只要角度（弧度，给程序） | `/yolo_detect/robot/bearing` |
| 相机坐标系下的点 `(x, z)` | `/yolo_detect/robot/point` |
| 看画了框的画面 | `/yolo_detect/debug_image` |

---

## 订阅（节点从相机读）

| 话题 | 类型 | 用途 |
|------|------|------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RGB，送进 YOLO |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | 对齐到彩色的深度，用来测距 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 内参 `fx, fy, cx, cy`，用来算角度 |

深度必须是 **aligned_depth**。`start_all.sh` 已带 `align_depth:=true`。没有对齐深度时，节点会卡住或测距无效。

查相机是否在出图：

```bash
rostopic hz /camera/color/image_raw
rostopic hz /camera/aligned_depth_to_color/image_raw
rostopic echo /camera/color/camera_info -n1
```

看分辨率（`width` / `height`，常见 640×480）：

```bash
rostopic echo /camera/color/image_raw -n1 | grep -E "width:|height:"
```

---

## 发布（节点往外发）

### 1. `/yolo_detect/detections` — 同时含距离和角度

| | |
|--|--|
| 类型 | `std_msgs/String`（内容是 JSON） |
| 何时发 | **每帧都发**（即使一个框都没有） |
| 适合 | 查模型是否在跑、拿全部检测、距离和角度一起用 |

```bash
rostopic hz /yolo_detect/detections
rostopic echo /yolo_detect/detections -n1
```

JSON 字段：

| 字段 | 含义 |
|------|------|
| `stamp` | 该帧彩色图时间戳（秒） |
| `frame_id` | 一般是 `camera_color_optical_frame` |
| `inference_ms` | 这一帧 YOLO 推理耗时（毫秒）。有数 = 模型在跑 |
| `target_class` | 当前跟踪的类别，默认 `robot` |
| `detections` | 框列表；没有目标时为 `[]` |

每个框：

| 字段 | 含义 |
|------|------|
| `class_id` / `class_name` | 类别 |
| `score` | 置信度 0～1 |
| `xyxy` | 像素框 `[x1, y1, x2, y2]` |
| `distance_m` | 距离（米），深度无效则为 `null` |
| `bearing_rad` | 水平方位角（弧度） |
| `bearing_deg` | 同上（度） |
| `x_cam_m` | 相机坐标系横向位置（米），左正 |

示例：

```json
{
  "stamp": 1788331732.01,
  "frame_id": "camera_color_optical_frame",
  "inference_ms": 113.39,
  "target_class": "robot",
  "detections": [
    {
      "class_id": 0,
      "class_name": "robot",
      "score": 0.74,
      "xyxy": [120, 80, 400, 360],
      "distance_m": 1.85,
      "bearing_rad": 0.21,
      "bearing_deg": 12.0,
      "x_cam_m": 0.39
    }
  ]
}
```

`detections: []` 表示模型在跑，但这一帧没检到目标（或置信度低于 `conf`，默认 0.55）。

---

### 2. `/yolo_detect/robot/distance`（及 `shelf/` 同构）

| | |
|--|--|
| 类型 | `std_msgs/Float32`，单位 **米** |
| 何时发 | **仅**检测帧 + 尺寸门控通过（跟踪保持帧不发，避免污染 EKF） |
| 配套 | `/yolo_detect/robot/valid`（Bool）、`/source`（`detect`/`track`/`size_reject`） |

`shelf` 同理：`/yolo_detect/shelf/distance` 等。参数 `publish_classes:=robot,shelf`。

---

### 3. `/yolo_detect/robot/bearing` 与 `bearing_deg`

| 话题 | 类型 | 单位 |
|------|------|------|
| `/yolo_detect/robot/bearing` | `Float32` | 弧度 |
| `/yolo_detect/robot/bearing_deg` | `Float32` | 度 |

和 `distance` 同时发，同一台最近（置信度最高）的 robot。人眼读数用 `bearing_deg`。

```bash
rostopic echo /yolo_detect/robot/bearing_deg -n1
```

约定：

- 参考：彩色相机 **光轴**（画面正中竖直方向）
- **0** = 目标在正前方
- **左正右负**
- 只在相机水平面内，**没有**上下 pitch

这是像素 + 内参算出来的水平偏角，**不是**底盘 IMU / 里程计的 yaw。含义上相当于「目标相对相机光轴的 yaw 偏角」。若相机没有正对车头，导航前还要加安装偏角。

公式（框中心像素 `u`，内参 `fx, cx`）：

```text
bearing = atan2(u - cx, fx)
```

距离不由角度推，而是检测框中心附近深度图的中值（米）。

---

### 4. `/yolo_detect/robot/point`

| | |
|--|--|
| 类型 | `geometry_msgs/PointStamped` |
| 坐标系 | `header.frame_id` = 彩色光心，一般 `camera_color_optical_frame` |
| 何时发 | 与 `distance` / `bearing` 相同 |

| 分量 | 含义 |
|------|------|
| `point.x` | 横向（米），左正 |
| `point.y` | 固定 0（未算高度） |
| `point.z` | 前方距离（米），与 `distance` 相同 |

几何关系：`bearing ≈ atan2(x, z)`。

```bash
rostopic echo /yolo_detect/robot/point -n1
```

---

### 5. `/yolo_detect/debug_image`

| | |
|--|--|
| 类型 | `sensor_msgs/Image`，`bgr8` |
| 分辨率 | 与彩色相机原图相同（常见 640×480），**不是** YOLO 的 `imgsz=640` |
| 何时发 | **有订阅者才发**（`image_view` / `rqt_image_view` 打开后才有） |

```bash
rosrun image_view image_view image:=/yolo_detect/debug_image
# 或
rqt_image_view    # 下拉选 /yolo_detect/debug_image，窗口可缩放
```

没有人订阅时，`rostopic hz /yolo_detect/debug_image` 会一直没消息，这是设计如此。`image_view` 按像素 1:1 开窗，远程桌面里会显得很小，可拖窗口放大。

---

## 发布条件对照

| 话题 | 节点活着就会注册 | 每帧都有数据 | 只有检到 robot 才有 |
|------|------------------|--------------|---------------------|
| `/yolo_detect/detections` | 是 | 是（空列表也发） | 否 |
| `/yolo_detect/robot/distance` | 是 | 否 | 是 |
| `/yolo_detect/robot/bearing` | 是 | 否 | 是 |
| `/yolo_detect/robot/bearing_deg` | 是 | 否 | 是 |
| `/yolo_detect/robot/point` | 是 | 否 | 是 |
| `/yolo_detect/debug_image` | 是 | 有人订阅才发 | 否（没框也会发原图） |

---

## 常用查询

```bash
# 节点在不在
rosnode list | grep yolo

# 话题列表
rostopic list | grep yolo_detect

# 模型是否在推理（应有 Hz，CPU 上约 1～5）
rostopic hz /yolo_detect/detections

# 这一帧检到了什么
rostopic echo /yolo_detect/detections -n1

# 最近 robot 的距离 / 角度（度）
rostopic echo /yolo_detect/robot/distance -n1
rostopic echo /yolo_detect/robot/bearing_deg -n1

# 消息类型
rostopic type /yolo_detect/robot/distance
rostopic info /yolo_detect/detections
```

---

## 常见现象

| 现象 | 含义 |
|------|------|
| `list` 里有话题，`hz` 无频率 | 已注册，但没在推理。查 RGB/深度是否都在、是否收到 `camera_info` |
| `detections` 有 Hz，JSON 里 `inference_ms` 有数 | 模型在跑 |
| `detections: []` | 在跑，画面里没过阈值的目标 |
| `distance` 一直无消息 | 没检到 robot，或深度无效。先看 detections |
| `debug_image` 无消息 | 还没有人订阅画面 |
| `control_transfer ... error: Success` | RealSense USB 噪音，可忽略 |

旧节点 `detect_ros.py` 发的是 `/detections`（无深度测距），和本节点不是同一套话题。
