#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$root/act_robot"
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths src/openarm_can src/openarm_description src/openarm_ros2 \
  --packages-select openarm_can openarm_description openarm_hardware openarm_bimanual_moveit_config openarm_bringup \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
