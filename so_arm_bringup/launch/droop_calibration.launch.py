#!/usr/bin/env python3
"""
Launch the automated droop-compensator calibration.

Brings up the MoveIt stack (follower.launch.py) and runs droop_calibration_node against it, then
shuts everything down when the node is done.

    ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4

The node switches the compensator off, sweeps rest -> ready -> rest `rounds` times, fits k_eff,
friction_offset and bias, writes them into droop_compensator.yaml, retunes the running controller
with them, and sweeps `verify_rounds` more times with the compensator on to check the error fell.
Needs MoveIt installed (see so_arm_moveit's README), like follower.launch.py's moveit mode. See
droop_calibration_node.py and so_arm_control's README ("Automated fitting").
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# name -> (default, description, parameter type; None = passed to follower.launch.py only)
STACK_ARGUMENTS = {
    'model': ('so101', 'so100 or so101'),
    'serial_port': ('', 'Serial port, e.g. COM4; empty uses the xacro default (/dev/ttySERVO)'),
    'use_mock': (
        '',
        'true: mock hardware (no droop, so only for trying the procedure with apply:=false)',
    ),
    'wrist_camera': ('false', 'Start the wrist camera driver (not needed for the calibration)'),
    'wrist_camera_urdf': (
        'true',
        'Keep the camera in the URDF. Leave it as it is on the arm: the gravity model '
        'the fit uses must match what is mounted',
    ),
}

NODE_ARGUMENTS = {
    'rounds': ('3', 'Sweeps rest -> ready -> rest to measure', int),
    'verify_rounds': ('1', 'Sweeps with the fitted compensator on, to verify', int),
    'fractions': (
        '0.25,0.5,0.75,1.0',
        'Poses on the way out, as fractions of rest -> ready; '
        'strictly increasing, ending at 1.0 (the way back retraces them)',
        str,
    ),
    'rest': ('', '5 comma-separated joint values; empty: the SRDF `rest` state', str),
    'ready': ('', '5 comma-separated joint values; empty: the SRDF `ready` state', str),
    'settle_time': ('3.0', 'Seconds to wait after each move before measuring', float),
    'average_time': ('1.0', 'Seconds of /joint_states averaged per measurement', float),
    'max_joint_speed': ('0.35', 'rad/s, limits how fast the sweep moves', float),
    'apply': ('true', 'false: measure and fit only, change nothing', bool),
    'profile': ('real', 'Block of droop_compensator.yaml to update', str),
    'min_improvement': (
        '2.0',
        'Interior-pose error must fall this many times on every joint',
        float,
    ),
    'rollback_on_failure': (
        'true',
        'Restore the config and the controller if verification fails',
        bool,
    ),
    'config_source': (
        '',
        'Workspace copy of droop_compensator.yaml; empty: found from the install tree',
        str,
    ),
    'output_dir': (
        '',
        'Where the CSVs, backups and report go; empty: ./droop_calibration/<time>',
        str,
    ),
    'startup_timeout': ('150.0', 'Seconds to wait for the stack to come up', float),
}


def generate_launch_description():
    declared = [
        DeclareLaunchArgument(name, default_value=default, description=text)
        for name, (default, text) in STACK_ARGUMENTS.items()
    ]
    declared += [
        DeclareLaunchArgument(name, default_value=default, description=text)
        for name, (default, text, _) in NODE_ARGUMENTS.items()
    ]

    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('so_arm_bringup'), 'launch', 'follower.launch.py']
            )
        ),
        # The sweep is planned and executed through MoveIt, so the follower must not start
        # tracking.
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in STACK_ARGUMENTS},
            'tracking': 'false',
        }.items(),
    )

    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
        for name, (_, _, kind) in NODE_ARGUMENTS.items()
    }
    parameters['model'] = ParameterValue(LaunchConfiguration('model'), value_type=str)
    parameters['use_mock'] = ParameterValue(LaunchConfiguration('use_mock'), value_type=str)
    calibration = Node(
        package='so_arm_control',
        executable='droop_calibration_node',
        name='droop_calibration',
        output='screen',
        parameters=[parameters],
    )

    # The calibration node is the point of this launch: when it finishes, so does the stack.
    stop_when_done = RegisterEventHandler(
        OnProcessExit(
            target_action=calibration,
            on_exit=[EmitEvent(event=Shutdown(reason='droop calibration finished'))],
        )
    )

    return LaunchDescription([*declared, stack, calibration, stop_when_done])
