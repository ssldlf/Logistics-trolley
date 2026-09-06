# leader_bridge — 头机状态短包桥

各车自己的 `roscore`。本包只把头机 `v / ω / yaw` 送到从机的 `/leader/odom`、`/leader/imu`。  
**32 字节报文定死**（`packet.py`），UDP 与后续 470 MHz/LoRa 共用；换链路只改 `TRANSPORT`。

## 车上目录

| 车 | IP | 用户 | 目录 |
|----|-----|------|------|
| carA 头机 | 10.1.1.115 | wheeltec | `/home/wheeltec/logisticsTrolley/leader_bridge/` |
| carB 从机 | 10.1.1.117 | cotek | `/home/cotek/instruct-9407/leader_bridge/` |

本机部署：

```bat
python code\scripts\deploy_leader_bridge.py
```

## 报文（不要改）

| 偏移 | 长度 | 字段 |
|------|------|------|
| 0 | 4 | `LC01` |
| 4 | 1 | version = 1 |
| 5 | 1 | src_id：0=carA 1=carB 2=carC |
| 6 | 1 | msg_type = 1（LEADER_STATE） |
| 7 | 1 | flags：odom / gyro / yaw |
| 8 | 2 | seq |
| 10 | 4 | t_ms |
| 14 | 4 | vx (m/s) |
| 18 | 4 | omega_z (rad/s) |
| 22 | 4 | yaw (rad) |
| 26 | 2 | CRC16-CCITT |
| 28 | 4 | reserved = 0 |

加字段必须升 `version`，不要占用 reserved 当临时字段。

## 本机自检（无 ROS）

```bash
python code/robot/leader_bridge/test_packet.py
```

应打印 `ALL PASS`（含本机 UDP 单播）。

## 车上联调（UDP）

三车 `ROS_MASTER_URI=http://127.0.0.1:11311`。`start_*.sh` 会覆盖轮趣 bashrc 里的 `192.168.0.100`。

**carA 10.1.1.115（头机）** — 先开底盘，再发桥：

```bash
roslaunch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch
bash ~/logisticsTrolley/leader_bridge/start_carA.sh
```

默认订 `/odom`、`/imu`，UDP 单播到 `10.1.1.117,10.1.1.118,10.1.1.119:25100`（从机没开也不影响）。

**carB 10.1.1.117（从机）** — 本机 roscore/smartGo 已开即可：

```bash
bash ~/instruct-9407/leader_bridge/start_carB.sh
rostopic hz /leader/odom
rostopic echo /leader_bridge/rx_debug -n1
```

然后照旧：

```bash
bash ~/instruct-9407/relative_ekf/start.sh
# debug 里 age_s.leader_odom / leader_imu 不应再是 -1
```

UDP 端口 **25100**。工控机防火墙若拦了：`sudo ufw allow 25100/udp`。

## 换成 LoRa / 透明数传

报文不变。模组当串口后：

```bash
# 头机
TRANSPORT=serial RATE_HZ=5 SERIAL_PORT=/dev/ttyUSB0 SERIAL_BAUD=9600 \
  bash ~/logisticsTrolley/leader_bridge/start_carA.sh

# 从机
TRANSPORT=serial SERIAL_PORT=/dev/ttyUSB0 SERIAL_BAUD=9600 \
  bash ~/instruct-9407/leader_bridge/start_carB.sh
```

电台需要 `pip3 install --user pyserial`。半双工时把 `RATE_HZ` 降到 5 左右，勿与从机回包对打。

## 参数

| 环境变量 | 默认 | 说明 |
|----------|------|------|
| `SRC_ID` | 0 | 头机 carA |
| `DESTS` | carA 脚本为 `10.1.1.117,10.1.1.118,10.1.1.119` | UDP 单播列表，可写 `ip:port` |
| `DEST_PORT` / `BIND_PORT` | 25100 | UDP 端口 |
| `RATE_HZ` | 20 | UDP 建议 20；LoRa 建议 5 |
| `ODOM_TOPIC` | `/odom` | 头机里程计 |
| `IMU_TOPIC` | carA 为 `/imu` | 有则覆盖 omega_z |
| `TRANSPORT` | `udp` | 换成 `serial` 即电台 |
| `ACCEPT_SRC` | 0 | 从机只收该 src_id |
| `KEEP_ROS_ENV` | 0 | 设为 1 则不改 ROS_MASTER_URI / ROS_IP |
