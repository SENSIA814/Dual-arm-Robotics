#!/usr/bin/env python3
"""Bounded verification of fake/inspection modes, including owned-process cleanup."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['fake', 'inspect'])
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    (root / 'log').mkdir(exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = '99'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_LOG_DIR'] = str(root / 'log/ros')
    required = [f'openarm_{side}_joint{i}' for side in ['left', 'right'] for i in range(1, 8)]
    required += [f'openarm_{side}_finger_joint1' for side in ['left', 'right']]
    log = open(root / f'log/{args.mode}-ros.log', 'w')
    proc = subprocess.Popen([str(root / 'run_driver.sh'), args.mode],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    report = {'mode': args.mode, 'ok': False}
    node = None
    try:
        rclpy.init()
        node = rclpy.create_node('openarm_migration_check')
        states = []
        description = []

        def on_state(msg):
            values = dict(zip(msg.name, msg.position))
            if all(n in values and math.isfinite(values[n]) for n in required):
                states.append((time.monotonic(), {n: values[n] for n in required}))

        node.create_subscription(JointState, '/joint_states', on_state, 10)
        node.create_subscription(String, '/robot_description', lambda msg: description.append(msg.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if proc.poll() is not None:
                raise RuntimeError(f'Driver exited with {proc.returncode}; see {log.name}')
            if len(states) >= 20 and states[-1][0] - states[0][0] >= 2 and description:
                break
        if not states or time.monotonic() - states[-1][0] > 1 or len(states) < 20:
            raise RuntimeError('Missing/fewer than 20 fresh complete joint-state messages')

        def call(service, service_type):
            client = node.create_client(service_type, service)
            if not client.wait_for_service(timeout_sec=10):
                raise RuntimeError(f'Unavailable: {service}')
            future = client.call_async(service_type.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=10)
            if not future.done() or future.result() is None:
                raise RuntimeError(f'No response: {service}')
            return future.result()

        hw = call('/controller_manager/list_hardware_components', ListHardwareComponents)
        report['hardware'] = [{'name': c.name, 'state': c.state.label, 'plugin': c.plugin_name}
                              for c in hw.component]
        expected_plugin = 'mock_components/GenericSystem' if args.mode == 'fake' else 'openarm_hardware/OpenArmHW'
        expected_state = 'active' if args.mode == 'fake' else 'inactive'
        assert len(hw.component) == 2
        assert all(c.state.label == expected_state and c.plugin_name == expected_plugin for c in hw.component)
        controllers = call('/controller_manager/list_controllers', ListControllers)
        report['controllers'] = {c.name: c.state for c in controllers.controller}
        expected_controllers = {'joint_state_broadcaster'}
        if args.mode == 'fake':
            expected_controllers |= {'left_joint_trajectory_controller', 'right_joint_trajectory_controller',
                                     'left_gripper_controller', 'right_gripper_controller'}
        assert set(report['controllers']) == expected_controllers
        assert all(s == 'active' for s in report['controllers'].values())
        assert node.count_publishers('/joint_states') == 1
        assert description
        model = ET.fromstring(description[-1])
        report['hardware_parameters'] = {
            c.attrib['name']: {p.attrib['name']: p.text for p in c.findall('./hardware/param')}
            for c in model.findall('ros2_control')}
        if args.mode == 'inspect':
            assert all(p.get('read_only') == 'true' for p in report['hardware_parameters'].values())
        report.update(ok=True, complete_messages=len(states), observed_seconds=states[-1][0]-states[0][0],
                      joint_positions=states[-1][1])
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                report['ok'] = False
                report['error'] = 'Owned diagnostic process did not exit after SIGINT'
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)
        report['process_returncode'] = proc.returncode
        log.close()
        (root / f'log/{args.mode}_verification.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
