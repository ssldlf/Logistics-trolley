#!/bin/bash
# car 119：头车正后方 2.5 m
set -eo pipefail
export ROBOT_ID="${ROBOT_ID:-follower3}"
export SLOT="${SLOT:-rear}"
export DES_R="${DES_R:-2.5}"
exec "$(cd "$(dirname "$0")" && pwd)/start.sh"
