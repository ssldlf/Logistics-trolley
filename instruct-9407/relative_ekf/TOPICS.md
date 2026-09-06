# relative_ekf 话题速查

节点：`/relative_ekf`  
车上目录：`/home/cotek/instruct-9407/relative_ekf/`  
启动：`bash start.sh`

坐标系：从机 `base_link`，**x 向前，y 向左**。输出是**头机相对从机**，不是地图坐标。

```text
/camera/imu  /leader/imu  /leader/odom  ──► 预测
/yolo_detect/robot/distance            ─┐
/yolo_detect/robot/bearing             ─┼─ 更新相对位置 ─► /relative_ekf/*
/yolo_detect/robot/point（备份）        ─┤
/uwb/distance                          ─┘
```

---

## 订阅

| 话题 | 类型 | 作用 |
|------|------|------|
| `/camera/imu` | `sensor_msgs/Imu` | 从机 D435i 合成 IMU，预测时钟 + 从机偏航 |
| `/camera/gyro/sample` | `sensor_msgs/Imu` | 无合成话题时用陀螺 |
| `/camera/accel/sample` | `sensor_msgs/Imu` | 加速度，无本车 odom 时弱积分平移 |
| `/leader/imu` | `sensor_msgs/Imu` | 头机 IMU（默认车体系 `leader_imu_frame:=base`） |
| `/leader/odom` | `nav_msgs/Odometry` | 头机里程计：车体平移/速度。可用 `odom_topic` 覆盖 |
| `/yolo_detect/robot/distance` | `std_msgs/Float32` | 相机光轴深度（米） |
| `/yolo_detect/robot/bearing` | `std_msgs/Float32` | 相机水平方位（弧度，左正） |
| `/yolo_detect/robot/point` | `geometry_msgs/PointStamped` | 同上，打包成 `(x 左, z 前)` |
| `/uwb/distance` | `std_msgs/Float32` | UWB 斜距（米） |

从机 odom 默认不订。需要时设 `ego_odom_topic`。有从机 IMU 时 odom **只刷新速度**，不把位姿增量再预测一遍，避免双计。

距离和方位由 `yolo_detect` **同一回调成对发出**，节点配对后再更新。`point` 是备份。

可选（驱动存在才订）：

| 话题 | 类型 |
|------|------|
| `/uwb/ranges` | `uwb_distance/UwbRangeArray` |
| `nlink_linktrack_nodeframe2` | `nlink_parser/LinktrackNodeframe2` |
| `/uwb/range` | `sensor_msgs/Range` |
| `/yolo_detect/detections` | JSON，需 `use_cam_json:=true` |

没有 UWB 时节点仍会跑。没有相机、只有 UWB 时先假定目标在正前方。没有 IMU 时用头机 odom 增量预测。

---

## 发布

| 话题 | 类型 | 含义 |
|------|------|------|
| `/relative_ekf/pose` | `geometry_msgs/PoseStamped` | `position.x/y` 相对位置 |
| `/relative_ekf/point` | `geometry_msgs/PointStamped` | `(x, y)` 米 |
| `/relative_ekf/odom` | `nav_msgs/Odometry` | 含速度与协方差 |
| `/relative_ekf/range` | `std_msgs/Float32` | 估计斜距（米） |
| `/relative_ekf/bearing` | `std_msgs/Float32` | 估计方位角（弧度） |
| `/relative_ekf/bearing_deg` | `std_msgs/Float32` | 同上（度） |
| `/relative_ekf/marker` | `visualization_msgs/Marker` | RViz 里看相对点 |
| `/relative_ekf/debug` | `std_msgs/String` | JSON：状态、`psi_deg`、新鲜度、计数 |

`debug` 里 `psi_deg` 是相对航向；`age_s.leader_imu` / `leader_odom` 看头机传感器是否在来。尚未初始化时这些话题**不发**。`age_s` 为 `-1` 表示该路还没来过。

---

## 常用查询

```bash
rostopic hz /camera/imu
rostopic hz /leader/imu
rostopic hz /leader/odom
rostopic echo /yolo_detect/robot/distance -n1
rostopic echo /uwb/distance -n1
rostopic echo /relative_ekf/debug -n1
rostopic echo /relative_ekf/pose -n1
```
