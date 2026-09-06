#!/bin/bash
# carB 10.1.1.117：本机 LinkTrack id=1，测到 id=0（carA）
set -eo pipefail
export UWB_LOCAL_ID="${UWB_LOCAL_ID:-1}"
export UWB_REMOTE_ID="${UWB_REMOTE_ID:-0}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
