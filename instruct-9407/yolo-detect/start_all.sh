#!/bin/bash
# RealSense + YOLO range detect
# Blocks on yolo node (normal). Ctrl+C to stop.
set -eo pipefail

ROOT="${YOLO_DETECT_ROOT:-$HOME/instruct-9407/yolo-detect}"
FORCE_RESTART_CAM="${FORCE_RESTART_CAM:-0}"
# Color 640x360 (16:9) keeps ~69° HFOV. 640x480 (4:3) crops to ~55°.
# Depth stays 640x480; align_depth warps it to color. 1280x720 often USB-fails on this IPC.
COLOR_WIDTH="${COLOR_WIDTH:-640}"
COLOR_HEIGHT="${COLOR_HEIGHT:-360}"
DEPTH_WIDTH="${DEPTH_WIDTH:-640}"
DEPTH_HEIGHT="${DEPTH_HEIGHT:-480}"
# default off: Motion Module often force-pauses on this IPC; set ENABLE_IMU=1 to try
ENABLE_IMU="${ENABLE_IMU:-0}"

source /opt/ros/noetic/setup.bash

if ! command -v roslaunch >/dev/null; then
  echo "[ERROR] roslaunch not found; source ROS first"
  exit 1
fi

camera_has_frames() {
  timeout 2 rostopic echo /camera/color/image_raw -n1 >/dev/null 2>&1
}

color_wh() {
  timeout 3 rostopic echo /camera/color/camera_info -n1 2>/dev/null | python3 -c "
import sys, re
t = sys.stdin.read()
w = re.search(r'width:\s*(\d+)', t)
h = re.search(r'height:\s*(\d+)', t)
print((w.group(1) if w else '0') + ' ' + (h.group(1) if h else '0'))
"
}

print_color_fov() {
  timeout 4 rostopic echo /camera/color/camera_info -n1 2>/dev/null | python3 -c "
import sys, re, math
t = sys.stdin.read()
w = re.search(r'width:\s*(\d+)', t)
h = re.search(r'height:\s*(\d+)', t)
k = re.search(r'K:\s*\[([^\]]+)\]', t)
if not (w and h and k):
    print('[FOV] 读不到 /camera/color/camera_info')
    raise SystemExit(0)
width, height = int(w.group(1)), int(h.group(1))
fx = float(k.group(1).split(',')[0])
hfov = 2 * math.degrees(math.atan(width / (2 * fx))) if fx > 1 else float('nan')
print('[FOV] color %dx%d  fx=%.1f  HFOV=%.1f deg  half=%.1f deg' % (
    width, height, fx, hfov, hfov / 2))
if abs(hfov - 69.0) <= 4.0:
    print('[FOV] OK, 接近 16:9 满视场 (~69°)')
elif abs(hfov - 55.0) <= 4.0:
    print('[FOV] 仍像 4:3 裁切 (~55°)，驱动可能没开到 640x360')
"
}

echo "=== stop old yolo (keep running camera if healthy) ==="
pkill -f yolo_detect_node 2>/dev/null || true
sleep 1

RS_PID=""
NEED_LAUNCH=1
if [ "$FORCE_RESTART_CAM" != "1" ] && camera_has_frames; then
  read -r CUR_W CUR_H <<EOF
$(color_wh)
EOF
  if [ "$CUR_W" = "$COLOR_WIDTH" ] && [ "$CUR_H" = "$COLOR_HEIGHT" ]; then
    echo "camera already ${CUR_W}x${CUR_H} -> skip relaunch"
    echo "force restart: FORCE_RESTART_CAM=1 bash $0"
    NEED_LAUNCH=0
  else
    echo "camera is ${CUR_W}x${CUR_H}, want ${COLOR_WIDTH}x${COLOR_HEIGHT} -> relaunch"
  fi
fi

if [ "$NEED_LAUNCH" = "1" ]; then
  echo "=== launch RealSense ${COLOR_WIDTH}x${COLOR_HEIGHT} (log: /tmp/realsense_start_all.log) ==="
  pkill -f realsense2_camera 2>/dev/null || true
  pkill -f rs_camera.launch 2>/dev/null || true
  sleep 2

  # Drop kernel UVC claim so librealsense can open streams
  echo ' ' | sudo -S modprobe -r uvcvideo 2>/dev/null || true
  sleep 1

  IMU_ARGS=""
  if [ "$ENABLE_IMU" = "true" ] || [ "$ENABLE_IMU" = "1" ]; then
    IMU_ARGS="enable_gyro:=true enable_accel:=true unite_imu_method:=linear_interpolation"
  else
    IMU_ARGS="enable_gyro:=false enable_accel:=false"
    echo "IMU disabled (ENABLE_IMU=0). relative_ekf can use /odom instead."
  fi

  # shellcheck disable=SC2086
  # initial_reset + explicit fps: otherwise driver may ignore width and fall back to 1280x720
  nohup roslaunch realsense2_camera rs_camera.launch \
    align_depth:=true \
    initial_reset:=true \
    color_width:="$COLOR_WIDTH" color_height:="$COLOR_HEIGHT" color_fps:=30 \
    depth_width:="$DEPTH_WIDTH" depth_height:="$DEPTH_HEIGHT" depth_fps:=30 \
    enable_sync:=true \
    $IMU_ARGS \
    >/tmp/realsense_start_all.log 2>&1 &
  RS_PID=$!
  echo "RealSense PID=$RS_PID"
fi

cleanup() {
  if [ -n "${RS_PID}" ]; then
    echo ""
    echo "=== exit: stop RealSense started by this script (pid=$RS_PID) ==="
    kill "$RS_PID" 2>/dev/null || true
    pkill -f realsense2_camera 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "=== wait camera frames (max 30s); each '.' ~1s ==="
CAM_OK=0
for i in $(seq 1 30); do
  if camera_has_frames; then
    CAM_OK=1
    echo ""
    echo "camera OK (~${i}s)"
    break
  fi
  printf "."
  sleep 1
done
echo ""

if [ "$CAM_OK" -ne 1 ]; then
  echo "[ERROR] camera not streaming"
  echo "Try:"
  echo "  1) bash $ROOT/recover_camera.sh"
  echo "  2) ENABLE_IMU=0 bash $ROOT/start_all.sh"
  echo "  3) tail -n 40 /tmp/realsense_start_all.log"
  tail -n 25 /tmp/realsense_start_all.log 2>/dev/null || true
  exit 1
fi

print_color_fov

if [ "${START_YOLO:-1}" = "0" ]; then
  trap - EXIT INT TERM
  echo "START_YOLO=0 -> 只开相机，不启 YOLO。相机保持运行。"
  exit 0
fi

echo "=== start yolo_detect (foreground; Ctrl+C to stop) ==="
echo "tip: YOLO_CONF=0.75 to reduce false positives"
bash "$ROOT/start.sh"
