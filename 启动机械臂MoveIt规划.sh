#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/openarm_moveit_pc"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo '在 PC 上启动 OpenArm V2 的 MoveIt + RViz 规划预览。'
  echo '选择 left_arm 或 right_arm，拖动末端标记，点击 Plan 查看轨迹。'
  echo '此入口使用本地模型状态，轨迹执行关闭。'
  exit 0
fi
rviz=true
if [[ "${1:-}" == --headless ]]; then rviz=false; shift; fi
(( $# == 0 )) || { echo '用法：启动机械臂MoveIt规划.sh [--headless|--help]' >&2; exit 2; }
if [[ ! -f "$root/install/local_setup.bash" ]]; then
  bash "$root/build.sh"
fi
source /opt/ros/humble/setup.bash
source "$root/install/local_setup.bash"
export ROS_DOMAIN_ID=191
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$root/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec 9>"$root/.preview.lock"
flock -n 9 || { echo 'MoveIt 规划预览已经运行，请使用已有窗口。' >&2; exit 1; }
echo 'OpenArm V2：PC 模型规划预览，KDL + OMPL。'
echo '在 RViz 的 Planning Group 选择 left_arm 或 right_arm，拖动末端标记后点击 Plan。'
echo '轨迹执行已关闭；按 Ctrl+C 退出。'
exec ros2 launch "$root/preview.launch.py" rviz:="$rviz"
