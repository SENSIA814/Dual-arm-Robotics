#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source "$PWD/install/local_setup.bash"

existing=$(pgrep -fc '^/opt/ros/humble/lib/controller_manager/ros2_control_node' || true)
if (( existing > 1 )); then
    echo "检测到多个控制器管理器，请先检查 ROS 进程。" >&2
    exit 1
fi
if (( existing == 1 )); then
    echo "检测到已运行的控制器，检查真机状态。"
    if /usr/bin/python3 "$PWD/openarm_real_ready.py"; then
        exit 0
    fi
    # Only recover the verified power-cycle case: all 16 fresh motor states
    # report disabled. Missing feedback, faults, or mixed states need inspection.
    if ! /usr/bin/python3 "$PWD/openarm_can_status.py" --all-disabled; then
        echo "电机状态不属于全部未使能，停止自动恢复，请检查。" >&2
        exit 1
    fi
    mapfile -t managers < <(pgrep -f '^/opt/ros/humble/lib/controller_manager/ros2_control_node' || true)
    if (( ${#managers[@]} != 1 )); then
        echo "控制器进程数量发生变化，停止自动恢复。" >&2
        exit 1
    fi
    launch_pid=$(ps -o ppid= -p "${managers[0]}" | tr -d ' ')
    launch_args=$(ps -o args= -p "$launch_pid" || true)
    if [[ "$launch_args" != *"ros2 launch $PWD/openarm_bimanual_headless.launch.py"* ||
          "$launch_args" != *"use_fake_hardware:=false"* ||
          "$launch_args" != *"left_can_interface:=can2"* ||
          "$launch_args" != *"right_can_interface:=can1"* ]]; then
        echo "不能确认旧控制器由预期的真机启动程序管理，停止自动恢复。" >&2
        exit 1
    fi
    echo "检测到旧驱动仍在运行但电机均未使能；即将重启驱动并重新使能双臂。请确保已支撑并可操作急停。"
    # The nohup launch process can inherit SIGINT ignored. Stop the verified
    # controller first so its hardware lifecycle runs, then stop its publisher
    # and the verified launch parent. Never force-kill a stuck controller.
    kill -INT "${managers[0]}"
    for attempt in {1..50}; do
        if ! kill -0 "${managers[0]}" 2>/dev/null; then break; fi
        sleep 0.2
    done
    if kill -0 "${managers[0]}" 2>/dev/null; then
        echo "旧控制器未正常退出，停止自动恢复，请检查。" >&2
        exit 1
    fi
    for child in $(pgrep -P "$launch_pid" || true); do
        child_args=$(ps -o args= -p "$child" || true)
        if [[ "$child_args" == /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher* ]]; then
            kill -INT "$child"
        fi
    done
    kill -TERM "$launch_pid" 2>/dev/null || true
    for attempt in {1..50}; do
        if ! kill -0 "$launch_pid" 2>/dev/null &&
           ! pgrep -f '^/opt/ros/humble/lib/controller_manager/ros2_control_node' >/dev/null; then break; fi
        sleep 0.2
    done
    if kill -0 "$launch_pid" 2>/dev/null ||
       pgrep -f '^/opt/ros/humble/lib/controller_manager/ros2_control_node' >/dev/null; then
        echo "旧驱动未完全退出，停止自动恢复，请检查。" >&2
        exit 1
    fi
fi

echo "即将使能两臂电机，请确认双臂有支撑且急停可用。"
if ! lsmod | grep '^peak_usb ' >/dev/null; then
    sudo modprobe peak_usb
fi

for entry in can1:0x0 can2:0x1; do
    interface=${entry%%:*}
    expected=${entry#*:}
    device="/sys/class/net/$interface"
    if [[ ! -e "$device/device" ]] || [[ "$(cat "$device/dev_id")" != "$expected" ]] ||
       [[ "$(basename "$(readlink -f "$device/device/driver")")" != "peak_usb" ]]; then
        echo "$interface 不是预期的 PEAK 通道，请检查接口映射。" >&2
        exit 1
    fi
    flags=$(ip -details link show "$interface")
    if [[ "$flags" == *"<NOARP,UP,"* ]]; then
        if [[ "$flags" != *"ERROR-ACTIVE"* || "$flags" != *"bitrate 1000000 "* || "$flags" != *"dbitrate 5000000 "* ]]; then
            echo "$interface 已启动但状态或速率不符合要求，请检查。" >&2
            exit 1
        fi
    else
        sudo ip link set "$interface" type can bitrate 1000000 dbitrate 5000000 fd on
        sudo ip link set "$interface" up
    fi
done

if pgrep -f '^/opt/ros/humble/lib/controller_manager/ros2_control_node' >/dev/null; then
    echo "其他控制器刚刚启动，请重试检查。" >&2
    exit 1
fi
nohup /opt/ros/humble/bin/ros2 launch "$PWD/openarm_bimanual_headless.launch.py" \
    arm_type:=v2.0 use_fake_hardware:=false left_can_interface:=can2 \
    right_can_interface:=can1 >"$PWD/openarm-real-start.log" 2>&1 </dev/null &
launch_pid=$!
echo "驱动启动中，日志: $PWD/openarm-real-start.log"
for attempt in {1..5}; do
    if grep -Eq '\[ERROR\] \[ros2_control_node[^]]*\]: process has died' "$PWD/openarm-real-start.log"; then
        echo "控制器启动失败，停止等待。电机状态详情：" >&2
        grep -E 'OpenArmHW.*(motor=|gripper enabled=|Activation failed)' "$PWD/openarm-real-start.log" | tail -12 >&2 || true
        # Only clean up children of this failed launch after the controller died.
        for child in $(pgrep -P "$launch_pid" || true); do
            child_args=$(ps -o args= -p "$child" || true)
            if [[ "$child_args" == *"/opt/ros/humble/lib/controller_manager/spawner "* ||
                  "$child_args" == /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher* ]]; then
                kill -TERM "$child" 2>/dev/null || true
            fi
        done
        kill -TERM "$launch_pid" 2>/dev/null || true
        echo "失败进程已清理，请先检查日志；不会反复尝试使能。" >&2
        exit 1
    fi
    if ! kill -0 "$launch_pid" 2>/dev/null; then
        echo "驱动进程退出，请查看日志。" >&2
        exit 1
    fi
    if /usr/bin/python3 "$PWD/openarm_real_ready.py"; then
        echo "启动完成。驱动后台运行，PID $launch_pid。"
        exit 0
    fi
    sleep 2
done
echo "驱动已启动但检查未通过，请查看日志。进程仍在运行，注意电机状态。" >&2
exit 1
