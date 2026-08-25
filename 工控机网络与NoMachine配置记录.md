# 工控机网络与 NoMachine 配置记录

记录日期：2026-08-25  
适用环境：AAEON 工控机，Ubuntu 20.04，4 口 Intel I210（`eth0`–`eth3`），NoMachine 远程桌面

---

## 1. 背景与机器清单

| IP | 说明 | eth3 目标地址 | 备注 |
|---|---|---|---|
| `10.1.1.117` | 车 B / LAN4 | `10.1.1.117/24` | 曾用 DHCP `10.1.1.106` |
| `10.1.1.118` | 工控机 | `10.1.1.118/24` | 曾冲突 `192.168.110.224` |
| `10.1.1.119` | 工控机 | `10.1.1.119/24` | eth0 另有 `192.168.200.130` |

**通用登录**

- SSH：`cotek@<IP>`，端口 22
- 密码：空格（一个空格字符）
- NoMachine：协议 **NX**，端口 **4000**，同一账号

**网口分工（常见配置）**

| 网口 | 典型用途 | 常见地址 |
|---|---|---|
| eth1 | 2D 激光雷达 | `192.168.158.111/24` |
| eth2 | 3D 雷达 | `192.168.1.50/24` |
| eth3 | LAN4 / 办公网 / TP-Link 网桥 | `10.1.1.x/24` |
| eth0 | 车上其它网络（视车型） | 如 `192.168.200.130/22` |

---

## 2. 核心问题：eth3 开机后 IP 不对

### 2.1 现象

- `ethtool eth3` 显示链路正常（如 100Mb/s / 1G，Link detected: yes）
- 但 eth3 地址变成 `10.1.1.106`（DHCP）或丢失 `192.168.x`，无法访问 TP-Link 网桥 `192.168.2.121`
- 明明网线插在 LAN4，IP 却不稳定

### 2.2 根因

多台工控机上存在 **多套配置互相覆盖**：

1. **`/etc/rc.local`**  
   旧脚本对 eth3 执行 `ip addr flush`，再写 `192.168.110.x` 等地址。

2. **NetworkManager 连接**  
   - `eth3-9407`：办公网静态或 DHCP  
   - `netplan-eth3`：另一套 `192.168.110.x` 静态或 DHCP  

3. **`/etc/netplan/50-cotek-init.yaml`**  
   仍声明 eth3 为 `192.168.110.x`，与 NM 重复。

4. **开机顺序**  
   `rc.local` flush → 写 192.168 → NM 链路起来后再 DHCP → 最终变成 `10.1.1.x`，`192.168` 丢失。

### 2.3 解决思路

- **只保留一套 eth3 主配置**（NetworkManager 连接 `eth3`）
- **`rc.local` 禁止 `flush eth3`**，只 `ip addr add` 补地址
- **禁用或改名 `netplan-eth3*.nmconnection`**，避免抢接口
- 可选：**dispatcher** 在 eth3 `up` 时再确保静态地址

### 2.4 标准修复命令（以 `10.1.1.118` 为例）

```bash
# 固化 eth3 静态（按实际 IP 改）
sudo nmcli connection modify eth3-9407 \
  connection.id eth3 \
  connection.interface-name eth3 \
  connection.autoconnect yes \
  connection.autoconnect-priority 100 \
  ipv4.method manual \
  ipv4.addresses 10.1.1.118/24 \
  ipv4.gateway 10.1.1.1 \
  ipv4.dns '172.18.1.92,172.18.1.93' \
  ipv4.ignore-auto-routes yes \
  ipv4.ignore-auto-dns yes \
  ipv4.may-fail no

# 禁用冲突的 netplan-eth3
sudo mv /etc/NetworkManager/system-connections/netplan-eth3.nmconnection \
  /etc/NetworkManager/system-connections/netplan-eth3.nmconnection.disabled

sudo nmcli connection reload
sudo nmcli connection up eth3
```

### 2.5 涉及文件

| 路径 | 作用 |
|---|---|
| `/etc/NetworkManager/system-connections/eth3-*.nmconnection` | **主配置**，开机生效 |
| `/etc/rc.local` | 开机脚本，勿 flush eth3 |
| `/etc/NetworkManager/dispatcher.d/99-eth3-aliases` | 网口 up 时补地址 |
| `/etc/netplan/50-cotek-init.yaml` | 应与 NM 一致，避免两套 eth3 |
| `/etc/netplan/01-network-manager-all.yaml` | renderer: NetworkManager |

**`rc.local` 正确片段示例：**

```bash
# eth3：不要 flush
ip link set eth3 up
ip addr add 10.1.1.118/24 dev eth3 2>/dev/null || true
```

---

## 3. NoMachine 远程桌面

### 3.1 SSH 与 NoMachine 区别

| | SSH | NoMachine (NX) |
|---|---|---|
| 内容 | 终端命令行 | Ubuntu 图形桌面 |
| 端口 | 22 | 4000 |
| 用途 | 改 IP、查日志 | 点设置、开图形程序 |

不接 HDMI 时，仍可通过 NoMachine 看图形界面（工控机需已装 NoMachine Server，GNOME 在跑）。

### 3.2 连接参数

- 主机：如 `10.1.1.118`
- 协议：**NX**（同局域网首选；SSH/HTTPS 用于隧道或网页）
- 端口：**4000**
- 用户：`cotek`

### 3.3 会话类型

| 类型 | 说明 |
|---|---|
| **Physical desktop** | 工控机本机登录的那套桌面 |
| **New virtual desktop** | NM 新建的虚拟桌面，不依赖 HDMI，Resize 更灵活 |

不插 HDMI 时若 Physical 黑屏或点不中，可试 **虚拟桌面**；注意与实体桌面文件/窗口可能不同。

### 3.4 画面模糊（Scale to window）

**原因：** 远程分辨率低（如 1024×768），`Scale to window` 把画面当图片拉伸。

**正确设置（连上后菜单 `Ctrl+Alt+0` → Display）：**

1. **关闭** `Scale to window`
2. **开启** `Resize remote display`（远程分辨率随窗口变化，像素 1:1）
3. 画质选 Best / High
4. 满屏用 NoMachine 全屏，不要靠 Scale 撑满

### 3.5 快捷键冲突（如 `Ctrl+Alt+T`）

- Ubuntu：`Ctrl+Alt+T` 打开终端
- NoMachine 默认：`Ctrl+Alt+T` 结束会话

**客户端（Windows）设置：**

1. NoMachine → **Settings → Input**
2. 取消 **Use keyboard shortcuts for quick actions**，或把 Terminate session 改成其它组合
3. 远程操作勾选 **Grab the keyboard input**

配置文件：`C:\Users\zzh\.nx\config\player.cfg`  
`Enable terminate session shortcut` 可设为 `false`。

### 3.6 客户端版本

本机曾用 NoMachine **7.10.2**，工控机 Server **9.x**。改热键在 7.x 的 Settings → Input 中即可，不必先升级。

---

## 4. 不插 HDMI：黑屏、鼠标点不中

### 4.1 现象

- 插 HDMI：NoMachine 正常
- 拔 HDMI：黑屏，或能看见界面但 **鼠标点不中文件**

### 4.2 根因

显卡检测到 HDMI **disconnected**，`xrandr` 无有效输出；NoMachine 连的是「已断开的物理桌面」，坐标与画面不一致。

### 4.3 解决步骤

**A. 立即生效（SSH 执行）**

```bash
export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority

xrandr --newmode "1920x1080_60.00" 173.00 1920 2048 2248 2576 \
  1080 1083 1088 1120 -hsync +vsync
xrandr --addmode HDMI-1 "1920x1080_60.00"
xrandr --output HDMI-1 --mode "1920x1080_60.00" --primary
```

**B. 登录后自动执行**

- 脚本：`/usr/local/bin/fix-hdmi-mode.sh`
- 自启：`/home/cotek/.config/autostart/fix-hdmi-mode.desktop`

**C. 开机内核参数（需重启后完全生效）**

编辑 `/etc/default/grub`：

```bash
GRUB_CMDLINE_LINUX_DEFAULT="quiet splash video=HDMI-A-1:1920x1080@60D"
```

然后：

```bash
sudo update-grub
```

**D. 长期最稳**

HDMI 口插 **HDMI 欺骗头**（几块钱），显卡始终认为有显示器。

**E. NoMachine**

改完分辨率后 **断开重连**；仍黑屏则 **重启工控机** 一次。

---

## 5. 各机器已执行改动摘要

### 10.1.1.117

- eth3 静态 `10.1.1.117/24`，网关 `10.1.1.1`
- 禁用冲突 `netplan-eth3`
- `rc.local` 不 flush eth3
- dispatcher `99-eth3-aliases`
- grub：`video=HDMI-A-1:1920x1080@60D`
- HDMI 强制 1920×1080 脚本

### 10.1.1.118

- eth3 静态 `10.1.1.118/24`（加固 NM 连接 `eth3`）
- 禁用 5 份 `netplan-eth3*`（原 `192.168.110.224`）
- `rc.local` 保留 eth1/eth2 雷达 IP，eth3 不 flush
- dispatcher、HDMI 1920×1080、grub 同上

### 10.1.1.119

- eth3 静态 `10.1.1.119/24`
- 禁用 `netplan-eth3`（原 DHCP / `192.168.110.225`）
- 同步 `50-cotek-init.yaml` 中 eth3 为 `10.1.1.119`
- `rc.local`、dispatcher、HDMI、grub 同上
- eth0 仍为 `192.168.200.130/22`（未改）

**备份位置（各机）：**

- `/etc/rc.local.bak-YYYYMMDD-HHMMSS`
- `/etc/default/grub.bak-YYYYMMDD-HHMMSS`
- `/tmp/nm-backup-YYYYMMDD-HHMMSS/`

---

## 6. 常用排查命令

```bash
# 地址与路由
ip -br addr
ip route

# eth3 详情
ip -4 addr show eth3
ethtool eth3

# NetworkManager
nmcli device status
nmcli connection show eth3

# 显示器（需 DISPLAY）
export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority
xrandr --query

# HDMI 硬件状态
for c in /sys/class/drm/card*-*; do
  [ -f "$c/status" ] && echo "$(basename $c) $(cat $c/status)"
done

# NoMachine
systemctl status nxserver
sudo /usr/NX/bin/nxserver --list

# 当前内核参数
cat /proc/cmdline
```

---

## 7. 验证清单（改完后）

- [ ] `ip -4 addr show eth3` 为目标静态 IP
- [ ] `ping -c1 10.1.1.1` 通
- [ ] `nmcli connection show eth3` 为 `manual`，`autoconnect: yes`
- [ ] 无活跃 `netplan-eth3.nmconnection` 抢 eth3
- [ ] `xrandr` 显示 `1920x1080`（或期望分辨率）
- [ ] NoMachine NX 连上，Resize remote display，画面清晰可点
- [ ] 重启后 IP 与分辨率仍正确

---

## 8. 参考：TP-Link 网桥（TL-CPE1300D）

- 接在工控机 **eth3**
- 管理地址常见：`192.168.2.121`
- 工控机需有 `192.168.2.x` 同网段地址才能访问管理页（或与网桥同 LAN 的 PC 访问）
- 教程用户名常为车型代号/cotek，密码常见 `123456`（以现场为准）

---

*本文档根据 2026-08-25 现场 SSH / NoMachine 调试整理，后续改 IP 时请同步修改 NM 连接、`rc.local` 与本文档。*
