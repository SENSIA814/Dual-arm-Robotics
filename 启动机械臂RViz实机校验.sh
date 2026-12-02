#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/openarm_live_pc"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'PC 上运行：S600 只读电机反馈 → Pinocchio 正运动学 → 双臂 MoveIt / RViz。'
  echo '电机不使能，不执行轨迹，不修改零位。请停止占用总线的上位机或驱动。'
  echo '用法：启动机械臂RViz实机校验.sh [--headless]'
  exit 0
fi
rviz=true
if [[ "${1:-}" == --headless ]]; then rviz=false; shift; fi
(( $# == 0 )) || { echo '参数错误；使用 --help 查看说明' >&2; exit 2; }
if [[ ! -f "$root/install/local_setup.bash" ]]; then bash "$root/build.sh"; fi
source "$root/environment.sh"
/usr/bin/python3 -c 'import pinocchio; print("Pinocchio", pinocchio.__version__)'
exec 9>"$root/.live.lock"
flock -n 9 || { echo '实机 RViz 校验已在运行，请使用已有窗口。' >&2; exit 1; }
echo '真实反馈校验：手臂使用原始角度，夹爪按各侧实测端点换算。左臂 PEAK 通道 1，右臂通道 0。'
echo '仅查询电机，MoveIt 执行关闭。手动逐关节移动，对照 RViz；Ctrl+C 退出。'
exec ros2 launch "$root/live.launch.py" rviz:="$rviz"
