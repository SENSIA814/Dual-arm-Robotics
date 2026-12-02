#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
cd "$root"
colcon --log-base log/build build --base-paths src \
  --packages-select openarm_description openarm_bimanual_moveit_config \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
