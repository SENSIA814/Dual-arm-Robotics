"""Jazzy entry point for the archived OpenArm V2 driver.

inspect leaves both hardware components inactive and loads only the state
broadcaster. Real motor activation is an explicit, separate mode.
"""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    description = Path(get_package_share_directory('openarm_description'))
    controllers = str(Path(get_package_share_directory('openarm_bringup')) /
                      'config/controllers/openarm_bimanual_controllers.yaml')
    robot_doc = xacro.process_file(
        str(description / 'assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro'),
        mappings={
            'robot_preset': 's600_bimanual',
            'arm_type': 'v2.0', 'bimanual': 'true', 'ros2_control': 'true',
            'use_fake_hardware': 'true' if mode == 'fake' else 'false',
            'right_can_interface': LaunchConfiguration('right_can_interface').perform(context),
            'left_can_interface': LaunchConfiguration('left_can_interface').perform(context),
            'can_fd': 'true',
        })
    if mode == 'inspect':
        for control in robot_doc.getElementsByTagName('ros2_control'):
            hardware = control.getElementsByTagName('hardware')[0]
            param = robot_doc.createElement('param')
            param.setAttribute('name', 'read_only')
            param.appendChild(robot_doc.createTextNode('true'))
            hardware.appendChild(param)
    robot = robot_doc.toxml()
    manager_parameters = [controllers]
    if mode == 'inspect':
        manager_parameters.append({'hardware_components_initial_state': {
            'inactive': ['openarm_left_hardware_interface',
                         'openarm_right_hardware_interface']}})
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot}], output='screen'),
        # Jazzy receives URDF on the topic; it no longer accepts the Humble
        # robot_description parameter as its URDF input.
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=manager_parameters, output='screen'),
    ]
    names = ['joint_state_broadcaster']
    if mode != 'inspect':
        names += ['left_joint_trajectory_controller', 'right_joint_trajectory_controller',
                  'left_gripper_controller', 'right_gripper_controller']
    actions.append(Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=names + ['-c', '/controller_manager', '--controller-manager-timeout', '30',
                           '--param-file', controllers]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='inspect', choices=['fake', 'inspect', 'real']),
        DeclareLaunchArgument('right_can_interface', default_value='can0'),
        DeclareLaunchArgument('left_can_interface', default_value='can1'),
        OpaqueFunction(function=nodes),
    ])
