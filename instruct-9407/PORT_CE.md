# 把编队栈移植到 carC（118）和 119

代码与 117 相同，**不要改控制律**。改的是：车上目录、UWB 模块 ID、槽位启动脚本。

## ID 约定

| 车 | IP | 角色 | UWB ID | 编队脚本 | 槽位 |
|----|-----|------|--------|----------|------|
| A 头机 | 10.1.1.115 | leader | 0 | 无编队 | — |
| B | 10.1.1.117 | 左后 | 1 | `formation_control/start_carB.sh` | left 1.5 m / −25° |
| C | 10.1.1.118 | 右后 | 2 | `formation_control/start_carC.sh` | right 1.5 m / +25° |
| 119 | 10.1.1.119 | 正后 | 3 | `formation_control/start_rear.sh` | rear 2.5 m |

NAssistant：四模块同一频点、**DR_MODE0**、NodeFrame2。B 的串口一帧里就能看到到 A/C/119 的距离。

## 拷哪些目录

从本仓库拷到目标车（与 117 一样放 `~/instruct-9407/`）：

- `code/robot/leader_bridge/`
- `code/robot/yolo_detect/` → 车上目录名 `yolo-detect/`
- `code/robot/relative_ekf/`
- `code/robot/uwb_bridge/`（含 `start_carC.sh` / `start_rear.sh`）
- `code/robot/formation_control/`（含 `peer_stop.py`、`start_carC.sh`、`start_rear.sh`）

118 指令可把 [COMMANDS_117.md](COMMANDS_117.md) 复制为车上 `~/instruct-9407/COMMANDS.md`，把 IP/脚本名换成下表。

## 每台从机启动（各开终端）

```bash
bash ~/instruct-9407/leader_bridge/start_carB.sh          # 收头机 UDP，118/119 同样这脚本
bash ~/instruct-9407/yolo-detect/start_all.sh
bash ~/instruct-9407/relative_ekf/start.sh
bash ~/instruct-9407/uwb_bridge/start_carC.sh             # 118；119 用 start_rear.sh
bash ~/instruct-9407/formation_control/start_carC.sh      # 118；119 用 start_rear.sh
```

建议 118/119 也限速（与 117 一样）：

```bash
export V_MAX=0.1 W_MAX=0.1
ENABLE_CMD=true bash ~/instruct-9407/formation_control/start_carC.sh
```

## 互撞（不用改代码）

- EKF 只用 `/uwb/distance`（到头机 ID=0）。
- 编队订 `/uwb/peers`，**忽略头机**，看其它从机。
- 停距 = 1.5 × Tracer Mini 车宽 0.416 m ≈ **0.624 m**；解除要再到 0.774 m 且连帧确认，避免噪声抖停。
- 现在只有 A+B 时 `peers` 里没有 2/3，B **不会**因互撞停车。C 上电进网后自动有 B–C。

关互撞：`PEER_STOP=false bash ~/instruct-9407/formation_control/start_carC.sh`

## 自检

```bash
rostopic echo /uwb/peers -n1          # nodes 里应有其它从机 id
rostopic echo /formation/debug -n1    # peer_stop / peer_id / peer_d
```

`peer_stop: true` 时若已 `ENABLE_CMD`，`/cmd_vel` 被置零。

## 本机以后再同步

```bat
python code\scripts\deploy_formation_control.py
python code\scripts\deploy_uwb_bridge.py
```

118/119 若账号目录不同，把对应 `deploy_*.py` 里的 host/user/remote 加一行即可。
