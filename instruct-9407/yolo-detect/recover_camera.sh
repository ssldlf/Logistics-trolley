#!/bin/bash
# 不拔插：软件复位 D435i USB，然后可再 start_all
set -eo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
python3 "$ROOT/usb_soft_reset_on_robot.py"
echo "若上方出现 Serial Number / devs 1，再运行:"
echo "  bash $ROOT/start_all.sh"
