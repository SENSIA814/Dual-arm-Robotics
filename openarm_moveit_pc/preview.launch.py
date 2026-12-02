"""PC-only OpenArm V2 planning preview, with trajectory execution disabled."""
from pathlib import Path
import itertools
import json
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def fixed_geometry_exclusions(config, root):
    """Exclude only collision geometry welded into the same rigid body.

    These links have no relative DOF; their modelled mounting overlaps cannot
    be changed by any arm plan. All moving-link collision checks remain.
    """
    urdf = ET.fromstring(config.robot_description['robot_description'])
    srdf = ET.fromstring(config.robot_description_semantic['robot_description_semantic'])
    parent = {link.attrib['name']: link.attrib['name'] for link in urdf.findall('link')}

    def representative(name):
        while parent[name] != name:
            name = parent[name]
        return name

    for joint in urdf.findall('joint'):
        if joint.attrib['type'] == 'fixed':
            a, b = joint.find('parent').attrib['link'], joint.find('child').attrib['link']
            parent[representative(b)] = representative(a)
    collision_links = [link.attrib['name'] for link in urdf.findall('link') if link.find('collision') is not None]
    existing = {tuple(sorted((p.attrib['link1'], p.attrib['link2']))) for p in srdf.findall('disable_collisions')}
    added = []
    for a, b in itertools.combinations(collision_links, 2):
        pair = tuple(sorted((a, b)))
        if representative(a) == representative(b) and pair not in existing:
            ET.SubElement(srdf, 'disable_collisions', link1=a, link2=b, reason='Fixed')
            added.append([a, b])
    config.robot_description_semantic['robot_description_semantic'] = ET.tostring(srdf, encoding='unicode')
    (root / 'log').mkdir(exist_ok=True)
    (root / 'log/fixed_geometry_exclusions.json').write_text(json.dumps(added, indent=2)+'\n')


def generate_launch_description():
    root = Path(__file__).resolve().parent
    description = Path(get_package_share_directory('openarm_description'))
    config = (
        MoveItConfigsBuilder('openarm', package_name='openarm_bimanual_moveit_config')
        .robot_description(
            file_path=str(description / 'assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro'),
            mappings={'robot_preset': 's600_bimanual', 'use_fake_hardware': 'true',
                      'ros2_control': 'false'})
        .robot_description_semantic(file_path='config/openarm_v2.0/openarm_bimanual.srdf')
        .robot_description_kinematics(file_path='config/openarm_v2.0/kinematics.yaml')
        .joint_limits(file_path='config/openarm_v2.0/joint_limits.yaml')
        .trajectory_execution(file_path='config/openarm_v2.0/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .planning_scene_monitor(publish_robot_description=True, publish_robot_description_semantic=True)
        .to_moveit_configs())
    fixed_geometry_exclusions(config, root)
    # The archived controller definitions actually use JointTrajectoryController
    # for the grippers, while its MoveIt mapping still names GripperCommand.
    manager = config.trajectory_execution['moveit_simple_controller_manager']
    for side in ['left', 'right']:
        manager[f'{side}_gripper_controller'].update(
            type='FollowJointTrajectory', action_ns='follow_joint_trajectory')
    params = config.to_dict()
    params['allow_trajectory_execution'] = False
    params['use_sim_time'] = False
    # No ros2_control node, hardware plugin, CAN connection or remote command
    # is started by this preview. Joint states belong to the local model.
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[config.robot_description], output='log'),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             parameters=[config.robot_description, {'rate': 30}], output='log'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=[params], output='log'),
        Node(package='rviz2', executable='rviz2', name='openarm_planning_preview',
             parameters=[params], arguments=['-d', str(root / 'openarm_planning.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='log'),
    ])
