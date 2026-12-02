#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
cd "$root"
colcon --log-base log/build build \
  --base-paths "$root/../openarm_s600/act_robot/src/openarm_description" \
               "$root/../openarm_s600/act_robot/src/openarm_ros2/openarm_bimanual_moveit_config" \
  --packages-select openarm_description openarm_bimanual_moveit_config \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
