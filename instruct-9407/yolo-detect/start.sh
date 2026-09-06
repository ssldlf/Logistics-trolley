#!/bin/bash
# YOLO + depth range (RealSense must already stream)
set -eo pipefail

ROOT="${YOLO_DETECT_ROOT:-$HOME/instruct-9407/yolo-detect}"
MODEL="${YOLO_MODEL:-$ROOT/best.pt}"
CONF="${YOLO_CONF:-0.55}"
IOU="${YOLO_IOU:-0.45}"
DEVICE="${YOLO_DEVICE:-cpu}"
TARGET="${YOLO_TARGET_CLASS:-robot}"

source /opt/ros/noetic/setup.bash

if [ ! -f "$MODEL" ]; then
  echo "[ERROR] model not found: $MODEL"
  exit 1
fi

export PYTHONPATH="$ROOT:${PYTHONPATH:-}"

echo "=== yolo_detect (range + bearing) ==="
echo "root=$ROOT model=$MODEL target=$TARGET device=$DEVICE conf=$CONF"

exec python3 "$ROOT/yolo_detect_node.py" \
  _root:="$ROOT" \
  _model_path:="$MODEL" \
  _conf:="$CONF" \
  _iou:="$IOU" \
  _device:="$DEVICE" \
  _target_class:="$TARGET" \
  _publish_classes:="${YOLO_PUBLISH_CLASSES:-robot,shelf}" \
  _enable_track:="${YOLO_ENABLE_TRACK:-true}" \
  _robot_width_m:="${YOLO_ROBOT_WIDTH_M:-0.25}" \
  _shelf_width_m:="${YOLO_SHELF_WIDTH_M:-1.20}"
