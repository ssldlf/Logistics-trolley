#!/bin/bash
# 无真机：假相机/UWB/IMU + EKF
set -euo pipefail

ROOT="${RELATIVE_EKF_ROOT:-$HOME/instruct-9407/relative_ekf}"
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$ROOT:${PYTHONPATH:-}"

echo "=== sim_sensors + relative_ekf（IMU，无里程计）==="
python3 "$ROOT/sim_sensors.py" &
SIM_PID=$!
cleanup() { kill "$SIM_PID" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
sleep 0.5
exec python3 "$ROOT/relative_ekf_node.py" \
  _camera_model:="${CAMERA_MODEL:-ekf}" \
  _imu_topic:=/camera/imu \
  _cam_distance_topic:=/yolo_detect/robot/distance \
  _cam_bearing_topic:=/yolo_detect/robot/bearing \
  _uwb_distance_topic:=/uwb/distance
