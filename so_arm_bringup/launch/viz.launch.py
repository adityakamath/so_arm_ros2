#!/usr/bin/env python3
"""
Visualisation for a running follower: RViz with the MotionPlanning panel and foxglove_bridge.

Start `follower.launch.py` first (it runs move_group); this only adds the viewers, so it can be
started, closed and restarted without touching the arm, from this computer or another one on the
same Zenoh network. `rviz:=false` / `foxglove:=false` leave either one out (both start by
default). foxglove_bridge serves Foxglove on ws://127.0.0.1:8765, so don't also run it separately
(`pixi run foxglove`) or the port is taken. The panel plans and executes while MoveIt is in
control (`tracking` false); while the arm tracks a leader or your own node it still shows the
arm, and plans execute once `tracking` is false again.

Use the same model, 6dof, pgripper, namespace and frame_prefix as the follower. The RViz setup
(fixed frame, move_group namespace) is built by so_arm_moveit's move_group.launch.py, which this
includes with move_group:=false so only RViz starts.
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
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument(
                'wrist_camera_urdf',
                default_value='true',
                description='as on the follower (so101 only)',
            ),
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
