#!/usr/bin/env bash
# Source this file before the live viewer or its verification scripts.
openarm_live_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$openarm_live_root/install/local_setup.bash"
openarm_pin_prefix="$openarm_live_root/vendor_ros/opt/ros/humble"
export LD_LIBRARY_PATH="$openarm_pin_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$openarm_pin_prefix/lib/python3.10/site-packages:$openarm_pin_prefix/local/lib/python3.10/dist-packages:$(dirname "$openarm_live_root")${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=192
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$openarm_live_root/log/ros"
mkdir -p "$ROS_LOG_DIR"
