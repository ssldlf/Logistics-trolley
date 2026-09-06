#!/bin/bash
# 在工控机 10.1.1.117 上启动 YOLO 检测（RealSense + ROS）
set -euo pipefail

ROOT="${LOGISTICS_DETECT_ROOT:-$HOME/instruct-9407}"
MODEL="${LOGISTICS_MODEL:-$ROOT/best.pt}"
CONF="${LOGISTICS_CONF:-0.55}"
IOU="${LOGISTICS_IOU:-0.45}"
DEVICE="${LOGISTICS_DEVICE:-cpu}"

source /opt/ros/noetic/setup.bash

if [ ! -f "$MODEL" ]; then
  echo "找不到模型: $MODEL"
  echo "请先在开发机运行 deploy_to_robot 上传 best.pt"
  exit 1
fi

# RealSense 话题（rs_camera.launch 默认）
IMAGE_TOPIC="${LOGISTICS_IMAGE_TOPIC:-/camera/color/image_raw}"

echo "=== logistics YOLO detect ==="
echo "model=$MODEL conf=$CONF device=$DEVICE"
echo "image=$IMAGE_TOPIC"

# 检查相机话题（最多等 15s）
if ! timeout 15 rostopic echo -n1 "$IMAGE_TOPIC" >/dev/null 2>&1; then
  echo "警告: 未收到 $IMAGE_TOPIC"
  echo "请先启动 RealSense:"
  echo "  roslaunch realsense2_camera rs_camera.launch"
  echo "或设置 LOGISTICS_IMAGE_TOPIC 指向其它相机话题"
fi

export PYTHONPATH="$ROOT:${PYTHONPATH:-}"
exec python3 "$ROOT/detect_ros.py" \
  _model_path:="$MODEL" \
  _conf:="$CONF" \
  _iou:="$IOU" \
  _device:="$DEVICE" \
  _image_topic:="$IMAGE_TOPIC"
