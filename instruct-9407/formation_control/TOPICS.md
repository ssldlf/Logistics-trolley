# formation_control 话题

## 订阅

| 话题 | 类型 | 说明 |
|------|------|------|
| `/relative_ekf/pose` | PoseStamped | 头机在从机体坐标 |
| `/relative_ekf/odom` | Odometry | 备用 |
| `/leader/odom` | Odometry | 头车 `twist.linear.x` 前馈 |

## 发布

| 话题 | 类型 | 说明 |
|------|------|------|
| `/formation/error` | Float32 | ‖p_act − p_des‖（m） |
| `/formation/error_ratio` | Float32 | 偏差率（对 ‖p_des‖） |
| `/formation/angle_error_deg` | Float32 | 方位角误差（度） |
| `/formation/tx_event` | String(JSON) | 事件触发通信载荷 |
| `/formation/tx_trigger` | Bool | 本拍是否触发 |
| `/formation/tx_rate_hz` | Float32 | 近 1 s 触发频率 |
| `/formation/debug` | String(JSON) | 调试：含 `v_leader`、`leader_still`、`v`/`w`、`v_raw`/`w_raw` |
| `/cmd_vel` | Twist | 仅 `enable_cmd:=true` |

考核对照：`error_ratio ≤ 5%`；`tx_rate_hz < 500`；角度误差比例 ≤ 20%。
