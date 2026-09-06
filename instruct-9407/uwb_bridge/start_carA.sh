#!/bin/bash
# carA 10.1.1.115：本机 LinkTrack id=0，测到 id=1（carB）
set -eo pipefail
export UWB_LOCAL_ID="${UWB_LOCAL_ID:-0}"
export UWB_REMOTE_ID="${UWB_REMOTE_ID:-1}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
