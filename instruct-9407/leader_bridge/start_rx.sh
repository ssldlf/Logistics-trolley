#!/bin/bash
# 从机：收短包 → /leader/odom /leader/imu
set -eo pipefail
# shellcheck disable=SC1091
source "$(cd "$(dirname "$0")" && pwd)/env.sh"

if ! timeout 3 rosnode list >/dev/null 2>&1; then
  echo "[leader_bridge] 连不上本机 roscore  ROS_MASTER_URI=$ROS_MASTER_URI ROS_IP=${ROS_IP:-}"
  echo "从机请先确认本机 roscore / smartGo 已开。"
  exit 1
fi

exec python3 "$ROOT/follower_rx_node.py" \
  _accept_src:="${ACCEPT_SRC:-0}" \
  _transport:="${TRANSPORT:-udp}" \
  _bind:="${BIND:-0.0.0.0}" \
  _bind_port:="${BIND_PORT:-25100}" \
  _leader_odom_topic:="${LEADER_ODOM_TOPIC:-/leader/odom}" \
  _leader_imu_topic:="${LEADER_IMU_TOPIC:-/leader/imu}" \
  _serial_port:="${SERIAL_PORT:-/dev/ttyUSB0}" \
  _serial_baud:="${SERIAL_BAUD:-9600}"
