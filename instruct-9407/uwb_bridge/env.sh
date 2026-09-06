#!/bin/bash
# 与 leader_bridge 相同：本机 roscore，覆盖轮趣 192.168.0.100
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"

if [ -f /opt/ros/noetic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
elif [ -f /opt/ros/melodic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
else
  echo "[uwb_bridge] 找不到 /opt/ros/{noetic,melodic}" >&2
  exit 1
fi

if [ "${KEEP_ROS_ENV:-0}" != "1" ]; then
  LAN_IP="$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^10\.1\.1\.' | head -n1)"
  if [ -z "$LAN_IP" ]; then
    LAN_IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
  fi
  export ROS_MASTER_URI="http://127.0.0.1:11311"
  if [ -n "$LAN_IP" ]; then
    export ROS_IP="$LAN_IP"
  fi
  unset ROS_HOSTNAME
fi
