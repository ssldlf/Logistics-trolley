#!/bin/bash
# LinkTrack 串口 → /uwb/distance
set -eo pipefail
# shellcheck disable=SC1091
source "$(cd "$(dirname "$0")" && pwd)/env.sh"

if ! timeout 3 rosnode list >/dev/null 2>&1; then
  echo "[uwb_bridge] 连不上本机 roscore  ROS_MASTER_URI=$ROS_MASTER_URI"
  exit 1
fi

exec python3 "$ROOT/uwb_node.py" \
  _port:="${UWB_PORT:-auto}" \
  _baud:="${UWB_BAUD:-921600}" \
  _local_id:="${UWB_LOCAL_ID:-0}" \
  _remote_id:="${UWB_REMOTE_ID:-1}" \
  _distance_topic:="${UWB_DISTANCE_TOPIC:-/uwb/distance}" \
  _peers_topic:="${UWB_PEERS_TOPIC:-/uwb/peers}"
