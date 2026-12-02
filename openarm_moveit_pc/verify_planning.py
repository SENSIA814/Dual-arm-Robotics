#!/usr/bin/env python3
"""Verify both arm IK and planning against the running PC preview; never execute."""
import copy
import json
import math
from pathlib import Path
import time

import rclpy
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetPositionIK, GetStateValidity
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    rclpy.init()
    node = rclpy.create_node('openarm_planning_verification')
    report = {'ok': False, 'arms': {}, 'mode': 'PC model preview, no trajectory execution'}
    received = []
    node.create_subscription(JointState, '/joint_states', lambda m: received.append(m), 10)

    def call(name, cls, request):
        client = node.create_client(cls, name)
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f'Unavailable service: {name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'Service timed out: {name}')
        result = future.result()
        node.destroy_client(client)
        return result

    try:
        deadline = time.monotonic() + 10
        while len(received) < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not received:
            raise RuntimeError('No model joint states')
        state = RobotState(joint_state=received[-1])
        state.joint_state.header.stamp = node.get_clock().now().to_msg()
        params = call('/move_group/get_parameters', GetParameters, GetParameters.Request(
            names=['allow_trajectory_execution',
                   'robot_description_kinematics.left_arm.kinematics_solver',
                   'robot_description_kinematics.right_arm.kinematics_solver']))
        report['execution_enabled'] = params.values[0].bool_value
        report['kinematics_plugins'] = [v.string_value for v in params.values[1:]]
        assert params.values[0].type == 1 and not report['execution_enabled']
        assert all(p == 'kdl_kinematics_plugin/KDLKinematicsPlugin' for p in report['kinematics_plugins'])
        valid = call('/check_state_validity', GetStateValidity, GetStateValidity.Request(robot_state=state))
        report['start_state_valid'] = valid.valid
        report['start_contacts'] = [(c.contact_body_1, c.contact_body_2) for c in valid.contacts]
        if not valid.valid:
            raise RuntimeError('Preview start state is in collision or out of bounds')
        trajectories = {}
        for side in ['left', 'right']:
            group, tip = f'{side}_arm', f'openarm_{side}_ee_base_link'
            target = copy.deepcopy(state)
            index = target.joint_state.name.index(f'openarm_{side}_joint4')
            target.joint_state.position[index] += .35
            fk = call('/compute_fk', GetPositionFK, GetPositionFK.Request(
                header=state.joint_state.header, fk_link_names=[tip], robot_state=target))
            assert fk.error_code.val == 1 and fk.pose_stamped
            request = GetPositionIK.Request()
            request.ik_request.group_name = group
            request.ik_request.robot_state = state
            request.ik_request.ik_link_name = tip
            request.ik_request.pose_stamped = fk.pose_stamped[0]
            request.ik_request.avoid_collisions = True
            request.ik_request.timeout.sec = 1
            ik = call('/compute_ik', GetPositionIK, request)
            report['arms'][side] = {'ik_error_code': ik.error_code.val}
            if ik.error_code.val != 1:
                raise RuntimeError(f'{side} IK failed: {ik.error_code.val}')
            fk_check = call('/compute_fk', GetPositionFK, GetPositionFK.Request(
                header=state.joint_state.header, fk_link_names=[tip], robot_state=ik.solution))
            a, b = fk.pose_stamped[0].pose.position, fk_check.pose_stamped[0].pose.position
            position_error = math.sqrt((a.x-b.x)**2 + (a.y-b.y)**2 + (a.z-b.z)**2)
            assert position_error < .001
            names = [f'openarm_{side}_joint{i}' for i in range(1, 8)]
            values = dict(zip(ik.solution.joint_state.name, ik.solution.joint_state.position))
            constraints = Constraints(name=f'{side}_preview_goal', joint_constraints=[
                JointConstraint(joint_name=n, position=values[n], tolerance_above=.001,
                                tolerance_below=.001, weight=1.0) for n in names])
            req = GetMotionPlan.Request()
            req.motion_plan_request.group_name = group
            req.motion_plan_request.start_state = state
            req.motion_plan_request.goal_constraints = [constraints]
            req.motion_plan_request.pipeline_id = 'ompl'
            req.motion_plan_request.num_planning_attempts = 3
            req.motion_plan_request.allowed_planning_time = 5.0
            req.motion_plan_request.max_velocity_scaling_factor = .1
            req.motion_plan_request.max_acceleration_scaling_factor = .1
            plan = call('/plan_kinematic_path', GetMotionPlan, req).motion_plan_response
            report['arms'][side].update(
                planning_error_code=plan.error_code.val, planning_time=plan.planning_time,
                points=len(plan.trajectory.joint_trajectory.points), ik_position_error_m=position_error)
            assert plan.error_code.val == 1 and len(plan.trajectory.joint_trajectory.points) >= 2
            assert set(plan.trajectory.joint_trajectory.joint_names) == set(names)
            trajectories[side] = message_to_ordereddict(plan)
        report['ok'] = True
        Path(__file__).with_name('log').joinpath('verified_trajectories.json').write_text(
            json.dumps(trajectories, ensure_ascii=False, indent=2)+'\n')
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
    finally:
        node.destroy_node()
        rclpy.shutdown()
    Path(__file__).with_name('log').joinpath('planning_verification.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
