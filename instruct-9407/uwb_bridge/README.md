# uwb_bridge — LinkTrack 车车测距

按 [Nooploop 资料下载](https://www.nooploop.com/cn/download/) 的 **NLink V1.4** 解析串口帧。  
测距在 UWB 空口完成，**不走 WiFi**。115 / 117 各自读自己模块，发布本机 `/uwb/distance`。从机 `relative_ekf` 已经订这个话题。

## 车上目录

| 车 | IP | 目录 | 启动 |
|----|-----|------|------|
| carA | 10.1.1.115 | `~/logisticsTrolley/uwb_bridge/` | `bash ~/logisticsTrolley/uwb_bridge/start_carA.sh` |
| carB | 10.1.1.117 | `~/instruct-9407/uwb_bridge/` | `bash ~/instruct-9407/uwb_bridge/start_carB.sh` |

约定：**carA 模块 ID=0，carB 模块 ID=1**（必须在 NAssistant 里设成这样）。

## NAssistant 配置（两台模块都要配）

1. 装 [NAssistant](https://www.nooploop.com/cn/download/)（Windows / Ubuntu）。  
2. 模块用 USB 接电脑，波特率 **921600**。  
3. 推荐 **分布式测距 DR_MODE0**（手册 Role=NODE）：  
   - 两模块同一频点 / 同一网络  
   - 一个 ID=0，一个 ID=1  
   - 输出协议勾选 **NodeFrame2**  
4. 也可用 LP：一头 TAG、一头 ANCHOR。本节点同时能解 **TagFrame0** 的 `dis0..dis7`。  
5. 配完插回各自工控机。不要和底盘串口抢同一个口。

## 本机自检

```bat
python code\robot\uwb_bridge\test_nlink.py
```

应打印 `ALL PASS`。车上：`pip3 install --user pyserial`

## 联调

两车 `roscore` 已开（各管各的）。另开终端：

```bash
# 115
bash ~/logisticsTrolley/uwb_bridge/start_carA.sh

# 117
bash ~/instruct-9407/uwb_bridge/start_carB.sh
rostopic hz /uwb/distance
rostopic echo /uwb/distance -n1
rostopic echo /uwb/debug -n1
```

指定串口（探测失败时）：

```bash
UWB_PORT=/dev/ttyUSB1 bash ~/instruct-9407/uwb_bridge/start_carB.sh
```

然后从机 EKF 的 `age_s.uwb` 不应再是 `-1`。

## 参数

| 环境变量 | carA / carB 默认 | 说明 |
|----------|------------------|------|
| `UWB_PORT` | `auto` | 自动找能解出 NLink 的口 |
| `UWB_BAUD` | `921600` | 与 NAssistant 一致 |
| `UWB_LOCAL_ID` | 0 / 1 | 本车模块 ID（仅日志） |
| `UWB_REMOTE_ID` | 1 / 0 | 对端 ID，用来挑距离 |

官方 ROS 包 `nlink_parser` 可选；本目录是纯 Python，不用编 catkin。
