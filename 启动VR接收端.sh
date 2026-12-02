#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=193 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$PWD/openarm_vr/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec /home/a/venv-teleop-xr/bin/python -m openarm_vr.receiver "$@"
