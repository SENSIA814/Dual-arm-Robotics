#!/usr/bin/env bash
openarm_motion_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$openarm_motion_root/../openarm_live_pc/environment.sh"
if [[ -f "$openarm_motion_root/install/local_setup.bash" ]]; then source "$openarm_motion_root/install/local_setup.bash"; fi
export LD_LIBRARY_PATH="$openarm_pin_prefix/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
export ROS_DOMAIN_ID="${OPENARM_MOTION_ROS_DOMAIN_ID:-193}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$openarm_motion_root/log/ros"
mkdir -p "$ROS_LOG_DIR"
