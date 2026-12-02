#!/usr/bin/env python3
"""Check the active controller manager and joint feedback."""
import math
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from openarm_can_status import require_enabled

rclpy.init()
node = rclpy.create_node("openarm_startup_check")
state = {"values": None, "stamp": 0.0}


def on_state(msg):
    values = dict(zip(msg.name, msg.position))
    names = [f"openarm_{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)]
    names += [f"openarm_{side}_finger_joint1" for side in ("left", "right")]
    if all(name in values and math.isfinite(values[name]) for name in names):
        state["values"] = values
        state["stamp"] = time.monotonic()


def on_description(msg):
    try:
        root = ET.fromstring(msg.data)
        state["can_mapping"] = {
            item.get("name"): next((p.text for p in item.findall("./hardware/param")
                                     if p.get("name") == "can_interface"), None)
            for item in root.findall("ros2_control")
        }
    except ET.ParseError:
        state["can_mapping"] = None

node.create_subscription(String, "/robot_description", on_description,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                    reliability=ReliabilityPolicy.RELIABLE))
node.create_subscription(JointState, "/joint_states", on_state, 10)
hardware = node.create_client(ListHardwareComponents, "/controller_manager/list_hardware_components")
controllers = node.create_client(ListControllers, "/controller_manager/list_controllers")


def call(client, service_type):
    if not client.wait_for_service(timeout_sec=10):
        raise RuntimeError("controller_manager 服务不可用")
    future = client.call_async(service_type.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=8)
    if future.result() is None:
        raise RuntimeError("controller_manager 未响应")
    return future.result()


try:
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline and not state["values"]:
        rclpy.spin_once(node, timeout_sec=0.2)
    while time.monotonic() < deadline:
        nodes = node.get_node_names_and_namespaces()
        if any(name == "controller_manager" for name, _ in nodes):
            break
        rclpy.spin_once(node, timeout_sec=0.2)
    publishers = node.count_publishers("/joint_states")
    managers = sum(name == "controller_manager" and namespace == "/" for name, namespace in node.get_node_names_and_namespaces())
    if publishers != 1 or managers != 1:
        raise RuntimeError(f"检测到 {publishers} 个关节状态发布者、{managers} 个控制器管理器")
    response = call(hardware, ListHardwareComponents)
    components = {item.name: item for item in response.component}
    for side in ("left", "right"):
        name = f"openarm_{side}_hardware_interface"
        item = components.get(name)
        if not item or item.class_type != "openarm_hardware/OpenArmHW" or item.state.label != "active":
            raise RuntimeError(f"{name} 不是已激活的真机驱动")
    response = call(controllers, ListControllers)
    active = {item.name for item in response.controller if item.state == "active"}
    required = {"joint_state_broadcaster", "left_joint_trajectory_controller",
                "right_joint_trajectory_controller", "left_gripper_controller",
                "right_gripper_controller"}
    if not required <= active:
        raise RuntimeError(f"控制器未就绪: {sorted(required - active)}")
    if not state["values"] or time.monotonic() - state["stamp"] > 1:
        raise RuntimeError("关节状态缺失或已过期")
    expected = {"openarm_left_hardware_interface": "can2", "openarm_right_hardware_interface": "can1"}
    deadline = time.monotonic() + 3
    while not state.get("can_mapping") and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    actual = state.get("can_mapping") or {}
    if any(actual.get(name) != can for name, can in expected.items()):
        raise RuntimeError(f"当前驱动 CAN 映射不正确：{actual}；需要左臂 can2、右臂 can1")
    require_enabled()
    print("左右臂真机驱动、控制器及电机已使能，收到 16 维关节状态。")
    for side in ("left", "right"):
        print(side, [round(state["values"][f"openarm_{side}_joint{i}"], 3) for i in range(1, 8)])
except Exception as error:
    print(f"检查未通过: {error}", file=sys.stderr)
    sys.exit(1)
finally:
    node.destroy_node()
    rclpy.shutdown()
