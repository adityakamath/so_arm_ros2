#!/usr/bin/env python3
"""
Joystick IK and gripper for a follower that is already running.

Starts only teleop_ik_node: it integrates the twist from joy_teleop and publishes joint positions
on `joint_commands_ext`. Use `moveit:=false use_leader:=false` on the follower so this is the source.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    six_dof = LaunchConfiguration('6dof').perform(context) == 'true'
    if six_dof and LaunchConfiguration('model').perform(context) != 'so101':
        raise ValueError('6dof is supported only for so101')
    if (
        LaunchConfiguration('pgripper').perform(context) == 'true'
        and LaunchConfiguration('model').perform(context) != 'so101'
    ):
        raise ValueError('pgripper is supported only for so101')
    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/')
    # TF frame IDs do not inherit a node's ROS namespace.
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context).strip() or (
        f'{namespace}/' if namespace else ''
    )

    config = f"{FindPackageShare('so_arm_bringup').perform(context)}/config/teleop.yaml"

    # Under a namespace, robot_state_publisher publishes TF frames under this
    # same prefix (see control.launch.py) - this node's frame params must match, or TF
    # lookups/broadcasts against the robot's actual tree silently fail to resolve.
    ik_frame_overrides = {'6dof': six_dof}
    if LaunchConfiguration('pgripper').perform(context) == 'true':
        # The pinion is fully open at its lower limit; the stock claw's midpoint would leave the
        # jaws half closed.
        ik_frame_overrides['gripper_open_fraction'] = 0.0
    if frame_prefix:
        ik_frame_overrides.update(
            {
                'default_parent_frame': f'{frame_prefix}base_footprint',
                'target_frame': f'{frame_prefix}ik_target',
            }
        )

    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
                Node(
                    package='so_arm_control',
                    executable='teleop_ik_node',
                    name='teleop_ik_node',
                    output='screen',
                    parameters=[config, ik_frame_overrides],
                ),
            ]
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('model', default_value='so101', choices=['so100', 'so101']),
        DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('pgripper', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='',
            description=(
                "Prefix matching control.launch.py's robot_state_publisher frame_prefix "
                '(e.g. "leader/"); empty = no prefix, the single-arm default.'
            ),
        ),
        DeclareLaunchArgument(
            'namespace', default_value='', description='ROS namespace for this arm'
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
