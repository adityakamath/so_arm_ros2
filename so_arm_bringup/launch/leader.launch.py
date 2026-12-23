#!/usr/bin/env python3
"""
Launch a read-only leader arm under /leader (torque off, moved by hand).

Publishes /leader/joint_states with TF frames prefixed "leader/"; no motion controllers. Start it
separately, then follow it with follower.launch.py (`moveit:=false`, `use_leader:=true`).
"""

import os
import subprocess
import xml.etree.ElementTree as ElementTree

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, TimerAction
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import load_urdf_config, VALID_MODELS

NAMESPACE = 'leader'


def read_only_urdf(urdf: str) -> str:
    """
    Return the URDF with every ros2_control <command_interface> removed.

    sts_hardware_interface treats a joint without command interfaces as read-only: torque is
    disabled at activation, it is never written to, and it is still read every cycle.
    """
    root = ElementTree.fromstring(urdf)
    for ros2_control in root.iter('ros2_control'):
        for joint in ros2_control.iter('joint'):
            for command_interface in joint.findall('command_interface'):
                joint.remove(command_interface)
    return ElementTree.tostring(root, encoding='unicode')


def launch_setup(context):
    model = LaunchConfiguration('model').perform(context)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # The follower's URDF on the real STS plugin. The leader is always real hardware - only the
    # follower can be mocked - so use_mock is pinned off. The camera isn't needed for joint
    # states.
    urdf_args = load_urdf_config(f'{pkg_desc}/config/urdf_config.yaml', model)
    urdf_args['use_mock'] = 'false'
    urdf_args['ros2_control_hardware_type'] = 'real'
    if serial_port:
        urdf_args['serial_port'] = serial_port
    if model == 'so101':
        urdf_args.update({'wrist_camera_urdf': 'false', '6dof': 'false'})
    command = [
        xacro,
        f'{pkg_desc}/urdf/{model}/{model}.urdf.xacro',
        *[
            f'{key}:={str(value).lower() if isinstance(value, bool) else value}'
            for key, value in urdf_args.items()
        ],
    ]
    urdf = subprocess.run(command, capture_output=True, text=True, check=True).stdout
    robot_description = {'robot_description': read_only_urdf(urdf)}

    control_yaml = f'{pkg_ctrl}/config/control.yaml'
    # Lyrical+ no longer forwards the controller_manager's parameters to controllers.
    spawner_params = (
        ['--param-file', control_yaml]
        if os.environ.get('ROS_DISTRO') in ('lyrical', 'rolling')
        else []
    )

    return [
        GroupAction(
            [
                PushRosNamespace(NAMESPACE),
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    name='robot_state_publisher',
                    output='log',
                    parameters=[
                        robot_description,
                        {'use_sim_time': use_sim_time, 'frame_prefix': f'{NAMESPACE}/'},
                    ],
                    arguments=['--ros-args', '--log-level', 'WARN'],
                ),
                Node(
                    package='controller_manager',
                    executable='ros2_control_node',
                    parameters=[robot_description, control_yaml, {'use_sim_time': use_sim_time}],
                    output='both',
                ),
                TimerAction(
                    period=2.0,
                    actions=[
                        Node(
                            package='controller_manager',
                            executable='spawner',
                            arguments=[
                                'joint_state_broadcaster',
                                '-c',
                                'controller_manager',
                                '--controller-manager-timeout',
                                '30',
                                *spawner_params,
                            ],
                            output='both',
                        )
                    ],
                ),
            ]
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'model',
                default_value='so101',
                description='so100 or so101',
                choices=list(VALID_MODELS),
            ),
            DeclareLaunchArgument(
                'serial_port',
                default_value='',
                description='Serial port of the leader arm; empty uses xacro default.',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                description='Use /clock from a simulator.',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
