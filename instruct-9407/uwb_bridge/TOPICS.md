# uwb_bridge 话题

节点：`/uwb_bridge`

| 话题 | 类型 | 说明 |
|------|------|------|
| `/uwb/distance` | `std_msgs/Float32` | 到对端模块的斜距（米）。`relative_ekf` 默认订这个 |
| `/uwb/debug` | `std_msgs/String` | JSON：local/remote id、各节点距离、ok/drop |

本节点只读串口，不发 UWB 载荷。头机 odom 仍走 `leader_bridge`。
