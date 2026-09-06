#!/bin/bash
# 头机：本车 /odom → 定死短包 UDP 单播给从机
set -eo pipefail
# shellcheck disable=SC1091
source "$(cd "$(dirname "$0")" && pwd)/env.sh"

if ! timeout 3 rosnode list >/dev/null 2>&1; then
  echo "[leader_bridge] 连不上本机 roscore  ROS_MASTER_URI=$ROS_MASTER_URI ROS_IP=${ROS_IP:-}"
  echo "头机请先开底盘，例如："
  echo "  roslaunch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch"
  exit 1
fi

exec python3 "$ROOT/leader_tx_node.py" \
  _src_id:="${SRC_ID:-0}" \
  _rate_hz:="${RATE_HZ:-20}" \
  _transport:="${TRANSPORT:-udp}" \
  _dests:="${DESTS:-10.1.1.117,10.1.1.118,10.1.1.119}" \
  _dest_port:="${DEST_PORT:-25100}" \
  _odom_topic:="${ODOM_TOPIC:-/odom}" \
  _imu_topic:="${IMU_TOPIC:-}" \
  _serial_port:="${SERIAL_PORT:-/dev/ttyUSB0}" \
  _serial_baud:="${SERIAL_BAUD:-9600}"
