#!/bin/bash
# 急停：杀掉编队控车，并向 /cmd_vel 连发零速。
# 用法：bash estop.sh
# 持续按住零速直到 Ctrl+C：HOLD=1 bash estop.sh
set -euo pipefail

if [ -f /opt/ros/noetic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
elif [ -f /opt/ros/melodic/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/melodic/setup.bash
fi
if [ -f "$HOME/wheeltec_robot/devel/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/wheeltec_robot/devel/setup.bash"
fi

LAN_IP="$(hostname -I 2>/dev/null | tr ' ' '\n' | grep -E '^10\.1\.1\.' | head -n1 || true)"
export ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}"
if [ -n "$LAN_IP" ]; then
  export ROS_IP="$LAN_IP"
fi
unset ROS_HOSTNAME

echo "[ESTOP] $(hostname) $(date '+%H:%M:%S') 杀控车进程"
pkill -f formation_node.py 2>/dev/null || true
pkill -f '/formation_control/start' 2>/dev/null || true
rosnode kill /formation_control 2>/dev/null || true
sleep 0.2

ZERO='linear: {x: 0.0, y: 0.0, z: 0.0}
angular: {x: 0.0, y: 0.0, z: 0.0}'

if [ "${HOLD:-0}" = "1" ]; then
  echo "[ESTOP] HOLD=1 持续发零速，Ctrl+C 结束（结束前不要再开 ENABLE_CMD）"
  rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "$ZERO"
else
  SECS="${ESTOP_SECS:-5}"
  echo "[ESTOP] 零速 ${SECS}s @ 20 Hz"
  timeout "$SECS" rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "$ZERO" || true
  echo "[ESTOP] 完成。若车还在动：拨遥控停车，或 HOLD=1 bash $0"
fi
