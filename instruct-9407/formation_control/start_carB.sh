#!/bin/bash
# carB 10.1.1.117：头车左后方 1.5 m / 25°
# ENABLE_CMD 默认关；若打开，v/ω 上限 0.1
set -eo pipefail
export ROBOT_ID="${ROBOT_ID:-follower1}"
export SLOT="${SLOT:-left}"
export DES_R="${DES_R:-1.5}"
export V_MAX="${V_MAX:-0.1}"
export W_MAX="${W_MAX:-0.1}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
