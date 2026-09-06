#!/bin/bash
# carA 10.1.1.115 头机
set -eo pipefail
export SRC_ID="${SRC_ID:-0}"
export DESTS="${DESTS:-10.1.1.117,10.1.1.118,10.1.1.119}"
export ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
export IMU_TOPIC="${IMU_TOPIC:-/imu}"
exec "$(cd "$(dirname "$0")" && pwd)/start_tx.sh"
