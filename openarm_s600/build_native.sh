#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mkdir -p "$root/build_native"
mapfile -t sources < <(find "$root/act_robot/src/openarm_can/src" -name '*.cpp' -type f | sort)
g++ -std=c++17 -O2 -Wall -Wextra -pthread \
  -I "$root/act_robot/src/openarm_can/include" \
  "$root/connection_probe.cpp" "${sources[@]}" \
  -o "$root/build_native/connection_probe"
