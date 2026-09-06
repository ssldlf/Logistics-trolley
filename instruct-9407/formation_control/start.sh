#!/bin/bash
# 编队控制。默认只算误差，不发 /cmd_vel。
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/noetic/setup.bash
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"

ARGS=(
  _robot_id:="${ROBOT_ID:-follower1}"
  _slot:="${SLOT:-left}"
  _enable_cmd:="${ENABLE_CMD:-false}"
  _kp_x:="${KP_X:-0.6}"
  _kp_y:="${KP_Y:-0.8}"
  _kp_yaw:="${KP_YAW:-1.2}"
  _v_max:="${V_MAX:-0.5}"
  _v_min:="${V_MIN:-0.0}"
  _w_max:="${W_MAX:-0.6}"
  _a_max:="${A_MAX:-0.35}"
  _alpha_max:="${ALPHA_MAX:-1.0}"
  _v_leader_still_eps:="${V_LEADER_STILL_EPS:-0.02}"
  _peer_stop:="${PEER_STOP:-true}"
  _body_width_m:="${BODY_WIDTH_M:-0.416}"
  _peer_stop_mult:="${PEER_STOP_MULT:-1.5}"
  _peer_clear_margin_m:="${PEER_CLEAR_MARGIN_M:-0.15}"
  _uwb_leader_id:="${UWB_LEADER_ID:-0}"
  _uwb_peer_ids:="${UWB_PEER_IDS:-}"
  _tx_min_period:="${TX_MIN_PERIOD:-0.02}"
  _tx_max_period:="${TX_MAX_PERIOD:-0.5}"
)
if [ -n "${DES_R:-}" ]; then
  ARGS+=(_des_r:="$DES_R")
fi
if [ -n "${DES_BEARING_DEG:-}" ]; then
  ARGS+=(_des_bearing_deg:="$DES_BEARING_DEG")
fi

exec python3 "$ROOT/formation_node.py" "${ARGS[@]}"
