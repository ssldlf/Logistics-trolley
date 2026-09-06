# formation_control — 编队控制

车上目录：`/home/cotek/instruct-9407/formation_control/`

**P + 头车线速度前馈 + 指令限斜率，没有 D。** 默认不发 `/cmd_vel`。

槽位：头车在从机体坐标（x 前、y 左）。相机正装。

| 车 | 脚本 | 相对头车 | \(r\) | 方位 | `DES_X, DES_Y` |
|----|------|----------|------|------|----------------|
| 117 | `start_carB.sh` | 左后 | **1.5 m** | −25° | 约 1.36, −0.63 |
| 118 | `start_carC.sh` | 右后 | 1.5 m | +25° | 约 1.36, +0.63 |
| 119 | `start_rear.sh` | 正后 | 2.5 m | 0° | 2.5, 0 |

117 与 118 中心距约 **1.27 m**。

## 本机自检

```bash
python code/robot/formation_control/test_offline.py
```

## 117 上跑（先定位，先别控车）

需要 `/relative_ekf/pose`，以及桥过来的 `/leader/odom`（前馈）。

```bash
bash ~/instruct-9407/formation_control/start_carB.sh
rostopic echo /formation/debug -n1
```

确认误差正常、现场安全后再：

```bash
ENABLE_CMD=true bash ~/instruct-9407/formation_control/start_carB.sh
```

117 即便打开控车，`start_carB.sh` 也把 **v、ω 上限都设成 0.1**（m/s 与 rad/s）。默认仍是 `ENABLE_CMD=false`，不会发 `/cmd_vel`。

## 急停

车上一键（优先 117）：

```bash
bash ~/instruct-9407/formation_control/estop.sh
```

持续按住零速（Ctrl+C 结束）：

```bash
HOLD=1 bash ~/instruct-9407/formation_control/estop.sh
```

本机 Windows 同时停 117+115：

```bat
python code\scripts\remote_estop.py
```

只停从机：`python code\scripts\remote_estop.py --117`  
物理遥控优先于软件急停。

丢定位超过 1 s 会把速度限斜率收到 0。

## 从机 UWB 互撞停车

Tracer Mini 手册车宽 **416 mm**。从机之间 UWB 距离（忽略头机 ID=0）滤波后连续低于 **1.5×车宽 ≈ 0.624 m** 则 `/cmd_vel` 置零。

噪声对策：EMA、连 5 帧才停、拉开到停距 +0.15 m 且连 10 帧才恢复、单帧跳变 >1 m 当野值丢掉。现在只有 A+B 时帧里没有其它从机，**不会误停**。C/E 进网后自动生效。

`/formation/debug` 看 `peer_stop`、`peer_id`、`peer_d`。关：`PEER_STOP=false`。

C/E 怎么拷：见仓库 [PORT_CE.md](../../PORT_CE.md)。

## 控制律

- \(v = v_L\cos\psi + k_x(p_x - p_{x,\mathrm{des}})\)
- \(\omega = k_y(p_y - p_{y,\mathrm{des}}) + k_\psi\psi\)
- \(v,\omega\) 再按 \(a_{\max}=0.35\,\mathrm{m/s^2}\)、\(\alpha_{\max}=1.0\,\mathrm{rad/s^2}\) 限斜率
- \(v\) 默认不小于 0（过近就停，不倒车）
- **头机停着则从机 \(\omega=0\)**：\(|v_L|\le 0.02\,\mathrm{m/s}\) 时强制角速度为 0，开机槽位没摆准时不会因角度原地转、转丢相机。头机一开始走（直线或绕圆都有线速度）才允许转。
- **不跟从机自己的 \(v\) 耦合**：转弯/走过近时从机 \(v\) 可能被裁到 0，但仍需要 \(\omega\)。走圆时头机 \(v=\omega R\neq 0\)（除非原地转）。

`/formation/debug` 里看 `v_leader`、`v`、`w`。头机停着时应是 `v=0, w=0`。

本机部署到 117：

```bat
python code\scripts\deploy_formation_control.py
```

改完后需在 117 **重启** 终端 4 的 `start_carB.sh` 才会加载新控制律。
