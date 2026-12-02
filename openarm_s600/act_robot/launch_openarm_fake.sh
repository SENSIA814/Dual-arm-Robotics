#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
exec ros2 launch "$PWD/openarm_bimanual_headless.launch.py" arm_type:=v2.0 use_fake_hardware:=true
