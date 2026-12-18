#!/usr/bin/env python3
"""
SO-ARM joystick IK + gripper teleop for a follower stack that is already running.

Starts only the teleop nodes: joy_teleop, teleop_ik_node and target_visualizer_node. They publish
joint positions on joint_commands_ext, the external input of so_arm_bringup's follower.launch.py.
Start the follower in tracking mode first (tracking:=true use_leader:=false, or the
`tracking` service); it does the control, the droop compensation and the writing to the hardware,
the mock or MuJoCo. This file starts no controller, no joint-state switch and no e-stop node.
The joy node is not started either: run `ros2 run joy joy_node` on the machine with the
controller plugged in. so_arm_bringup's teleop.launch.py starts both in one command.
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

    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    config = f'{pkg_ctrl}/config/teleop.yaml'

    # Under a namespace, robot_state_publisher publishes TF frames under this
    # same prefix (see control.launch.py) - these nodes' frame params must match, or TF
    # lookups/broadcasts against the robot's actual tree silently fail to resolve.
    joy_frame_overrides = {}
    ik_frame_overrides = {'6dof': six_dof}
    if LaunchConfiguration('pgripper').perform(context) == 'true':
        # The pinion is fully open at its lower limit; the stock claw's midpoint would leave the
        # jaws half closed.
        ik_frame_overrides['gripper_open_fraction'] = 0.0
    visualizer_frame_overrides = {}
    if frame_prefix:
        joy_frame_overrides = {
            'teleop.axis_mappings.header-frame_id.value': f'{frame_prefix}base_footprint',
        }
        ik_frame_overrides.update(
            {
                'default_parent_frame': f'{frame_prefix}base_footprint',
                'target_frame': f'{frame_prefix}ik_target',
            }
        )
        visualizer_frame_overrides = {
            'parent_frame': f'{frame_prefix}base_footprint',
            'target_frame': f'{frame_prefix}ik_target',
        }

    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
                Node(
                    package='joy_teleop',
                    executable='joy_teleop',
                    name='joy_teleop',
                    output='screen',
                    parameters=[config, joy_frame_overrides],
                ),
                Node(
                    package='so_arm_control',
                    executable='teleop_ik_node',
                    name='teleop_ik_node',
                    output='screen',
                    parameters=[config, ik_frame_overrides],
                ),
                # bool_toggle_node, joint_state_switch_node, target_visualizer_node: one
                # process, one
                # MultiThreadedExecutor - none of these touch the actuation path or need an
                # isolated
                # numpy ABI (unlike teleop_ik_node above), and they always launch together
                # anyway. See
                # teleop_support_node.py's own docstring.
                # No name= here: each of the three keeps its own hardcoded node name in code, and
                # launch_ros's name= would emit a bare -r __node:=<name> remap that renames every
                # rclpy.Node in the process to it - breaking all three nodes' /**/<own_name>:
                # yaml lookup.
                Node(
                    package='so_arm_control',
                    executable='target_visualizer_node',
                    name='target_visualizer_node',
                    output='screen',
                    parameters=[config, visualizer_frame_overrides],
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
