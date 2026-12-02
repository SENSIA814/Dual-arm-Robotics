#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=171
./launch_openarm_fake.sh >openarm-fake.log 2>&1 &
launch_pid=$!
trap 'kill -TERM "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
if ! /usr/bin/python3 - <<'PY'
import time
import rclpy
from controller_manager_msgs.srv import ListControllers
from sensor_msgs.msg import JointState

required = {
    "joint_state_broadcaster",
    "left_joint_trajectory_controller", "right_joint_trajectory_controller",
    "left_gripper_controller", "right_gripper_controller",
}
rclpy.init()
node = rclpy.create_node("openarm_fake_check")
client = node.create_client(ListControllers, "/controller_manager/list_controllers")
joint_names = set()
subscription = node.create_subscription(
    JointState, "/joint_states", lambda msg: joint_names.update(msg.name), 10
)
try:
    if not client.wait_for_service(timeout_sec=15):
        raise RuntimeError("Controller manager service unavailable")
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=2)
        if future.result():
            active = {c.name for c in future.result().controller if c.state == "active"}
            if required <= active and len(joint_names) >= 16:
                print("Active controllers:", ", ".join(sorted(active)))
                print("Joint states received:", len(joint_names))
                break
        rclpy.spin_once(node, timeout_sec=0.5)
    else:
        raise RuntimeError(f"Controllers or joint states not ready: {sorted(joint_names)}")
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
then
  tail -35 openarm-fake.log >&2
  exit 1
fi
