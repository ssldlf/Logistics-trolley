#!/bin/bash
# relative EKF: camera + UWB + IMU/odom
set -eo pipefail

ROOT="${RELATIVE_EKF_ROOT:-$HOME/instruct-9407/relative_ekf}"
source /opt/ros/noetic/setup.bash
if [ -f "$HOME/nooploop_ws/devel/setup.bash" ]; then
  source "$HOME/nooploop_ws/devel/setup.bash"
elif [ -f "$HOME/catkin_ws/devel/setup.bash" ]; then
  source "$HOME/catkin_ws/devel/setup.bash"
fi

export PYTHONPATH="$ROOT:${PYTHONPATH:-}"

MODEL="${CAMERA_MODEL:-ekf}"
echo "=== relative_ekf predict=IMU/odom update=camera+UWB ==="

exec python3 "$ROOT/relative_ekf_node.py" \
  _camera_model:="$MODEL" \
  _adaptive:="${ADAPTIVE:-true}" \
  _imu_topic:="${IMU_TOPIC:-/camera/imu}" \
  _gyro_topic:="${GYRO_TOPIC:-/camera/gyro/sample}" \
  _accel_topic:="${ACCEL_TOPIC:-/camera/accel/sample}" \
  _leader_imu_topic:="${LEADER_IMU_TOPIC:-/leader/imu}" \
  _leader_odom_topic:="${LEADER_ODOM_TOPIC:-/leader/odom}" \
  _ego_odom_topic:="${EGO_ODOM_TOPIC:-}" \
  _cam_distance_topic:="${CAM_DISTANCE_TOPIC:-/yolo_detect/robot/distance}" \
  _cam_bearing_topic:="${CAM_BEARING_TOPIC:-/yolo_detect/robot/bearing}" \
  _cam_point_topic:="${CAM_POINT_TOPIC:-/yolo_detect/robot/point}" \
  _cam_valid_topic:="${CAM_VALID_TOPIC:-/yolo_detect/robot/valid}" \
  _require_cam_valid:="${REQUIRE_CAM_VALID:-true}" \
  _uwb_distance_topic:="${UWB_DISTANCE_TOPIC:-/uwb/distance}" \
  _uwb_ranges_topic:="${UWB_RANGES_TOPIC:-/uwb/ranges}" \
  _nlink_topic:="${NLINK_TOPIC:-nlink_linktrack_nodeframe2}" \
  _uwb_remote_id:="${UWB_REMOTE_ID:--1}"
