#!/bin/bash
# carC 10.1.1.118：头车右后方 1.5 m / 25°
set -eo pipefail
export ROBOT_ID="${ROBOT_ID:-follower2}"
export SLOT="${SLOT:-right}"
export DES_R="${DES_R:-1.5}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
