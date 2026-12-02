#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$root/../openarm_live_pc/environment.sh"
export CMAKE_PREFIX_PATH="$openarm_pin_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
/usr/bin/python3 - "$openarm_pin_prefix" <<'PY'
# ROS binary packages contain absolute paths for their Python imported targets.
# Relocate only those target references inside this workspace-local extraction.
from pathlib import Path
import sys
p=Path(sys.argv[1])
for f in p.rglob('*.cmake'):
    s=f.read_text();updated=s.replace('"/opt/ros/humble/lib/python3.10/site-packages/','"'+str(p)+'/lib/python3.10/site-packages/')
    if updated!=s:f.write_text(updated)
PY
cd "$root"
colcon --log-base log/build build --base-paths src --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
