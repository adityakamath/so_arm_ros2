#!/usr/bin/env python3
"""Single-arm SO-ARM MoveIt Servo bringup: moveit.launch.py with servo:=true, i.e. the control
stack in the `servo` controller mode (joint jog streaming to forward_position_controller) plus
move_group and Servo. Takes the same arguments as moveit.launch.py."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moveit_launch = PathJoinSubstitution(
        [FindPackageShare('so_arm_bringup'), 'launch', 'moveit.launch.py'])
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(moveit_launch),
        launch_arguments={'servo': 'true'}.items(),
    )])
