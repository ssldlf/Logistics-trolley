# carB 10.1.1.117（从机）指令

SSH：`ssh cotek@10.1.1.117`  
车上副本：`~/instruct-9407/COMMANDS.md`  
各车自己的 `roscore`（本机 smartGo 一般已开），不要改 `ROS_MASTER_URI` 去连 115。

四个步骤各开一个终端。编队默认**不发** `/cmd_vel`。

---

## cotek自身程序

开启节点：
/camera/realsense2_camera
/camera/realsense2_camera_manager
/rosout
/teleop_keybord
/tracer_base_node

source /opt/ros/noetic/setup.bash
source /home/cotek/cotek/cotek_ws/devel/setup.bash
roslaunch tracer_bringup tracer_bridge.launch


单独键盘:
rosrun teleop_twist_keyboard teleop_twist_keyboard.py __name:=teleop_keybord



## 启动（四个终端）

**终端 1 — 收头车短包 → `/leader/odom` `/leader/imu`**

```bash
bash ~/instruct-9407/leader_bridge/start_carB.sh
```

**终端 2 — 相机 + YOLO（若相机已是 640x360 会直接接着用）**

```bash
bash ~/instruct-9407/yolo-detect/start_all.sh
```

**终端 3 — 相对定位**

```bash
bash ~/instruct-9407/relative_ekf/start.sh
```

**终端 4 — 编队（默认仍不发 `/cmd_vel`）**

```bash
bash ~/instruct-9407/formation_control/start_carB.sh
```

槽位：头车左后方 **1.5 m / 25°**。先看误差，确认安全再控车。

开机不必完美摆初始角/距。头机停着时从机 **\(v=0\) 且 \(\omega=0\)**，不会因角度误差原地转。头机一开始走才允许转；从机自己的 \(v\) 被裁小（过近、转弯）仍可有 \(\omega\)。

UWB（可选，另开终端）：

```bash
bash ~/instruct-9407/uwb_bridge/start_carB.sh
```

---

## 自检

```bash
rostopic hz /leader/odom
rostopic echo /yolo_detect/robot/distance -n1
rostopic echo /relative_ekf/pose -n1
rostopic echo /relative_ekf/debug -n1
rostopic echo /formation/debug -n1
```

`relative_ekf` debug 里 `age_s.leader_odom` 不应是 `-1`。  
`/formation/debug` 应有 `px/py`，且 `hold` 为 false。  
头机停着时应 `leader_still=true` 且 `w`/`w_raw` 为 0；头机走起来后 `leader_still=false` 才允许转。

---

## 停车 / 急停

软件急停（杀编队节点 + `/cmd_vel` 零速 5 秒）：

```bash
bash ~/instruct-9407/formation_control/estop.sh
```

持续按住零速（Ctrl+C 结束）：

```bash
HOLD=1 bash ~/instruct-9407/formation_control/estop.sh
```

各终端：`Ctrl+C`。真急了拨底盘遥控。

---

## 以后才开控车（先别用）

```bash
ENABLE_CMD=true bash ~/instruct-9407/formation_control/start_carB.sh
```
