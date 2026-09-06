#!/bin/bash
# carC 10.1.1.118：本机 LinkTrack id=2，测到 id=0（carA）；同帧还有 1/3 给从机互撞
set -eo pipefail
export UWB_LOCAL_ID="${UWB_LOCAL_ID:-2}"
export UWB_REMOTE_ID="${UWB_REMOTE_ID:-0}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
