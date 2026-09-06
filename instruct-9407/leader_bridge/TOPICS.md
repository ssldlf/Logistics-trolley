# leader_bridge 话题

节点：头机 `/leader_tx`，从机 `/follower_rx`  
车上：carA `/home/wheeltec/logisticsTrolley/leader_bridge/`，carB `/home/cotek/instruct-9407/leader_bridge/`

## 头机订阅

| 话题 | 类型 | 说明 |
|------|------|------|
| `/odom` | Odometry | 必选。取 `twist.linear.x`、yaw；无 IMU 时用 `twist.angular.z` |
| `/imu`（可选） | Imu | `IMU_TOPIC` 非空时覆盖 `omega_z` |

## 头机发布

| 话题 | 说明 |
|------|------|
| `/leader_bridge/tx_debug` | 约 1 Hz 文本，确认在发 |

空口：UDP 单播 32 字节，默认端口 25100。

## 从机发布

| 话题 | 类型 | 说明 |
|------|------|------|
| `/leader/odom` | Odometry | `relative_ekf` 默认订这个 |
| `/leader/imu` | Imu | 主要填 `angular_velocity.z` |
| `/leader_bridge/rx_debug` | String | ok/drop/seq |

从机本车 `/odom`、`/camera` 不动。UWB 仍走本机模块，不经本桥。
