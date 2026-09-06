#!/bin/bash
# carB 10.1.1.117 从机
set -eo pipefail
export ACCEPT_SRC="${ACCEPT_SRC:-0}"
exec "$(cd "$(dirname "$0")" && pwd)/start_rx.sh"
