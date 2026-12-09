#!/usr/bin/env python3
"""
Launch record/replay for the selected arm.

Records joint states, motor state interfaces and TF to mcap, then replays them as commands.
Record/replay neither controls nor calibrates the robot.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.substitutions import FindPackageShare
import yaml


def launch_setup(context):
    six_dof = LaunchConfiguration('6dof').perform(context) == 'true'
    if six_dof and LaunchConfiguration('model').perform(context) != 'so101':
        raise ValueError('6dof is supported only for so101')
    recordings_dir = LaunchConfiguration('recordings_dir').perform(context).strip()
    output_topic = LaunchConfiguration('record_replay_output_topic').perform(context).strip()
    estop_status_topic = (
        LaunchConfiguration('record_replay_estop_status_topic').perform(context).strip()
    )
    replay_loops = LaunchConfiguration('replay_loops').perform(context).strip()
    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/')

    pkg_bringup = FindPackageShare('so_arm_bringup').perform(context)
    config = f'{pkg_bringup}/config/record_replay.yaml'

    with open(config) as config_file:
        params = yaml.safe_load(config_file)['/**/record_replay_node']['ros__parameters']
    if six_dof:
        names = params['joint_names']
        names.insert(names.index('wrist_roll_joint'), 'wrist_yaw_joint')
    overrides = {'joint_names': params['joint_names']}
    if recordings_dir:
        overrides['recordings_dir'] = recordings_dir
    if output_topic:
        overrides['output_topic'] = output_topic
    if estop_status_topic:
        overrides['estop_status_topic'] = estop_status_topic
    if replay_loops:
        overrides['replay_loops'] = int(replay_loops)

    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
                Node(
                    package='so_arm_bringup',
                    executable='record_replay_node',
                    name='record_replay_node',
                    output='screen',
                    parameters=[config, overrides],
                ),
            ]
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument('model', default_value='so101', choices=['so100', 'so101']),
        DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'recordings_dir',
            default_value='',
            description="Override record_replay_node's recordings_dir; empty uses yaml value.",
        ),
        DeclareLaunchArgument(
            'record_replay_output_topic',
            default_value='',
            description="Override record_replay_node's output_topic; empty uses yaml value.",
        ),
        DeclareLaunchArgument(
            'record_replay_estop_status_topic',
            default_value='',
            description=(
                "Override record_replay_node's estop_status_topic; empty uses yaml value."
            ),
        ),
        DeclareLaunchArgument(
            'replay_loops',
            default_value='',
            description=(
                "Override record_replay_node's replay_loops (0 = loop forever, N>0 = exactly "
                'N total passes); empty uses yaml value.'
            ),
        ),
        DeclareLaunchArgument(
            'namespace', default_value='', description='ROS namespace for this arm'
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
