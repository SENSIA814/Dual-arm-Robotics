#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/openarm_motion_pc"
sim=false;rviz=true;panel=true;vr=false
for arg in "$@"; do
  case "$arg" in
    --simulate) sim=true;;
    --headless) rviz=false;panel=false;;
    --vr) vr=true;panel=false;;
    --help|-h) echo 'PC: Pinocchio 逆解 + 双臂 MoveIt + RViz + S600 真机控制面板。默认连接真机但不使能；--simulate 使用无 CAN 的模拟器；--headless 不打开窗口。'; exit 0;;
    *) echo "未知参数: $arg" >&2; exit 2;;
  esac
done
[[ -f "$root/install/local_setup.bash" && -x "$root/install/openarm_pinocchio_ik/lib/openarm_pinocchio_ik/openarm_state_validator" && -f "$root/install/openarm_pinocchio_ik/lib/libgripper_panel.so" ]] || bash "$root/build.sh"
source "$root/environment.sh"
exec 9>"$root/.motion.lock"
flock -n 9 || { echo '规划会话已在运行，请使用已有窗口。'; exit 1; }
echo "OpenArm Pinocchio IK / MoveIt — simulation=$sim"
echo '初始状态 DISABLED；启动不使能、不回零。由你在面板使能后，在 RViz 执行规划。'
exec ros2 launch "$root/motion.launch.py" simulation:="$sim" rviz:="$rviz" panel:="$panel" vr:="$vr"
