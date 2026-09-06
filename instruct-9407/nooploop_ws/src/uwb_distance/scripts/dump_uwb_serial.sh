#!/bin/bash
# 查看 UWB 串口原始数据（需先停止 roslaunch，否则会占用串口）
# 用法: ./dump_uwb_serial.sh [设备] [波特率] [秒数]

PORT="${1:-/dev/ttyACM0}"
BAUD="${2:-921600}"
SEC="${3:-5}"

if pgrep -x linktrack >/dev/null; then
  echo "警告: linktrack 正在运行，串口被占用。请先 Ctrl+C 停掉 roslaunch。"
  echo "或改用: rostopic echo /nlink_linktrack_nodeframe3  查看已解析数据"
  exit 1
fi

if [ ! -e "$PORT" ]; then
  echo "设备不存在: $PORT"
  ls -la /dev/ttyACM* /dev/serial/by-id/ 2>/dev/null
  exit 1
fi

echo "=== 串口: $PORT @ $BAUD, 采集 ${SEC}s ==="
stty -F "$PORT" "$BAUD" raw -echo -icanon min 0 time 1

timeout "$SEC" cat "$PORT" | tee /tmp/uwb_serial_raw.bin | xxd -g 1 | head -40

BYTES=$(wc -c < /tmp/uwb_serial_raw.bin 2>/dev/null || echo 0)
echo "--- 共收到 ${BYTES} 字节 ---"
if [ "$BYTES" -gt 0 ]; then
  echo "Nooploop 帧通常以 0x55 开头，可用: xxd /tmp/uwb_serial_raw.bin | less"
fi
