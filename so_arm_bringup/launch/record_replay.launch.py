#!/usr/bin/env python3
"""
Launch record_replay_node: record episodes (one MCAP each) from a running follower stack.

Start it next to follower.launch.py; `source:=leader|ext|moveit` picks the action stream.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import load_config


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    six_dof = arg('6dof') == 'true'
    if six_dof and arg('model') != 'so101':
        raise ValueError('6dof is supported only for so101')
    config = f'{FindPackageShare("so_arm_bringup").perform(context)}/config/record_replay.yaml'
    params = load_config(config, six_dof)['/**/record_replay_node']['ros__parameters']
    overrides = {
        'joint_names': params['joint_names'],
        'model': arg('model'),
        'six_dof': six_dof,
        'source': arg('source'),
    }
    for name, key in (('datasets_dir', 'datasets_dir'), ('dataset', 'dataset')):
        if arg(name):
            overrides[key] = arg(name)
    if arg('fps'):
        overrides['fps'] = int(arg('fps'))
    if arg('episode_time_s'):
        overrides['episode_time_s'] = float(arg('episode_time_s'))
    namespace = arg('namespace').strip('/')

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
    def text(name, default, description, choices=None):
        return DeclareLaunchArgument(
            name, default_value=default, description=description, choices=choices
        )

    declared_arguments = [
        text('model', 'so101', 'Arm model', ['so100', 'so101']),
        text('6dof', 'false', 'SO101 six-DOF wrist', ['true', 'false']),
        text('namespace', '', 'ROS namespace for this arm'),
        text('use_sim_time', 'false', 'Use the simulated clock'),
        text('source', 'leader', 'Which stream is the action', ['leader', 'ext', 'moveit']),
        text('dataset', '', 'Open a session on this dataset at start-up; empty = use session/start'),
        text('datasets_dir', '', "Override record_replay_node's datasets_dir"),
        text('fps', '', "Override the dataset's fps (default 30)"),
        text('episode_time_s', '', 'End each episode after this many seconds (0 = manual)'),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
