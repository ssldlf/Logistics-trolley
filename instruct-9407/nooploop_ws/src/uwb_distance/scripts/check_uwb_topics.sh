#!/bin/bash
# 快速检查 UWB 相关话题是否有数据
# 用法: ./check_uwb_topics.sh [等待秒数，默认2]

WAIT="${1:-2}"
source "$(dirname "$0")/../../../devel/setup.bash" 2>/dev/null || true
source /opt/ros/noetic/setup.bash 2>/dev/null || source /opt/ros/melodic/setup.bash

topics=(
  /nlink_linktrack_anchorframe0
  /nlink_linktrack_data_transmission
  /nlink_linktrack_nodeframe2
  /nlink_linktrack_nodeframe3
  /nlink_linktrack_nodeframe4
  /nlink_linktrack_nodeframe5
  /uwb/pose
  /uwb/ranges
)

printf "%-40s %-8s %-10s\n" "TOPIC" "STATUS" "Hz(2s)"
for t in "${topics[@]}"; do
  if ! rostopic list 2>/dev/null | grep -qx "$t"; then
    printf "%-40s %-8s %-10s\n" "$t" "MISSING" "-"
    continue
  fi
  if timeout "$WAIT" rostopic echo -n 1 "$t" >/dev/null 2>&1; then
    hz=$(timeout "$WAIT" rostopic hz "$t" 2>/dev/null | awk '/average rate/ {print $3; exit}')
  else
    hz=""
  fi
  if [ -n "$hz" ]; then
    printf "%-40s %-8s %-10s\n" "$t" "ACTIVE" "$hz"
  elif timeout "$WAIT" rostopic echo -n 1 "$t" >/dev/null 2>&1; then
    printf "%-40s %-8s %-10s\n" "$t" "ACTIVE" "slow"
  else
    printf "%-40s %-8s %-10s\n" "$t" "NO DATA" "-"
  fi
done
