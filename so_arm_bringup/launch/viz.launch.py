#!/usr/bin/env python3
"""
RViz (MotionPlanning panel) and foxglove_bridge for a running follower.

Start follower.launch.py first; `rviz:=false` / `foxglove:=false` skip either. Use the same model,
6dof, pgripper, namespace and frame_prefix as the follower. Foxglove is on ws://127.0.0.1:8765.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    FrontendLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import VALID_MODELS


def generate_launch_description():
    moveit = get_package_share_directory('so_arm_moveit')
    forwarded = [
        'model',
        '6dof',
        'pgripper',
        'namespace',
        'frame_prefix',
        'use_sim_time',
        'wrist_camera_urdf',
        'kinematics_solver',
    ]
    arguments = {name: LaunchConfiguration(name) for name in forwarded}
    arguments.update({'rviz': LaunchConfiguration('rviz'), 'move_group': 'false'})
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'model',
                default_value='so101',
                choices=list(VALID_MODELS),
                description='so100 or so101',
            ),
            DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('pgripper', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'namespace', default_value='', description='ROS namespace of the follower'
            ),
            DeclareLaunchArgument(
                'frame_prefix', default_value='', description='tf frame prefix of the follower'
            ),
            DeclareLaunchArgument(
                'wrist_camera_urdf',
                default_value='true',
                description='as on the follower (so101 only)',
            ),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument(
                'kinematics_solver', default_value='pick_ik', choices=['pick_ik', 'kdl']
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='true',
                choices=['true', 'false'],
                description='Start RViz with the MotionPlanning panel.',
            ),
            DeclareLaunchArgument(
                'foxglove',
                default_value='true',
                choices=['true', 'false'],
                description='Start foxglove_bridge (Foxglove connects to ws://127.0.0.1:8765).',
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(f'{moveit}/launch/move_group.launch.py'),
                launch_arguments=arguments.items(),
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
            IncludeLaunchDescription(
                # Resolved only when foxglove:=true, so RViz alone works without foxglove_bridge.
                FrontendLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('foxglove_bridge'),
                            'launch',
                            'foxglove_bridge_launch.xml',
                        ]
                    )
                ),
                condition=IfCondition(LaunchConfiguration('foxglove')),
            ),
        ]
    )
