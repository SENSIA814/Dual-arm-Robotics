#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"
case "${1:-}" in
  fake|inspect|real) mode="$1"; shift ;;
  *) echo 'Usage: run_driver.sh fake|inspect|real';
     echo 'fake: simulated hardware; inspect: actual feedback, motors not activated; real: ACTIVATE MOTORS';
     exit 2 ;;
esac
if (( $# )); then echo 'Unexpected arguments' >&2; exit 2; fi
source /opt/ros/jazzy/setup.bash
source "$root/act_robot/install/local_setup.bash"
export ROS_DOMAIN_ID=99
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$root/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec 9>"$root/.driver.lock"
flock -n 9 || { echo 'An OpenArm driver/check is already running' >&2; exit 1; }
if [[ "$mode" != fake ]]; then
  # Identity is based on PEAK channel numbers, not enumeration order.
  mapfile -t ports < <(python3 -c 'from configure_can import identify; print("\n".join(p["interface"] for p in identify()))' 2>/dev/null)
  if (( ${#ports[@]} != 2 )); then echo 'Cannot identify PEAK Pro FD ports' >&2; exit 1; fi
  python3 "$root/configure_can.py" --apply > "$root/log/can_configuration.json"
  "$root/build_native/connection_probe" "${ports[0]}" > "$root/log/preflight_channel0.json"
  "$root/build_native/connection_probe" "${ports[1]}" > "$root/log/preflight_channel1.json"
  if [[ "$mode" == real ]]; then
    echo 'Activating both arms; inherited wiring assumption: PEAK channel 0 = right, channel 1 = left.'
  fi
else
  ports=(can0 can1)
fi
exec ros2 launch "$root/s600_bimanual.launch.py" mode:="$mode" \
  right_can_interface:="${ports[0]}" left_can_interface:="${ports[1]}"
