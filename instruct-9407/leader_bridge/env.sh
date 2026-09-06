#!/bin/bash
# 被 start_*.sh source。按脚本所在目录定位，覆盖轮趣出厂 ROS_IP=192.168.0.100。
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"

if [ -f /opt/ros/noetic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
elif [ -f /opt/ros/melodic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
else
  echo "[leader_bridge] 找不到 /opt/ros/{noetic,melodic}" >&2
  exit 1
fi

if [ -f "$HOME/wheeltec_robot/devel/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/wheeltec_robot/devel/setup.bash"
elif [ -f "$HOME/catkin_ws/devel/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/catkin_ws/devel/setup.bash"
fi

# 各车自己的 master。交互式 bashrc 里可能还是 192.168.0.100，这里强制改掉。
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
