#!/usr/bin/env python3
"""
Launch the wrist camera using the OpenCV camera node.

Wrist camera: this repo's one deployment of the generic opencv_camera_node executable. Not
included by control.launch.py itself (a camera isn't control) - teleop.launch.py and
follower.launch.py gate it on wrist_camera:=true + ros2_control_hardware_type:=real.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    index_or_path = LaunchConfiguration('index_or_path').perform(context).strip()
    camera_info_url = LaunchConfiguration('camera_info_url').perform(context).strip()
    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/')

    pkg_bringup = FindPackageShare('so_arm_bringup').perform(context)
    config = f'{pkg_bringup}/config/wrist_camera.yaml'

    overrides = {
        # Placeholder calibration (FOV-derived, not measured) - see the file's own header.
        # Override with a real one via the camera_info_url launch arg once you have it.
        'camera_info_url': camera_info_url
        or f'{pkg_bringup}/config/wrist_camera_calibration.yaml',
    }
    if index_or_path:
        overrides['index_or_path'] = index_or_path

    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                Node(
                    package='so_arm_bringup',
                    executable='opencv_camera_node',
                    name='wrist_camera_node',
                    output='screen',
                    parameters=[config, overrides],
                ),
            ]
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'index_or_path',
            default_value='',
            description=(
                "Override wrist_camera_node's index_or_path (a Linux /dev/video* path or a "
                'macOS camera index - differs per machine); empty uses yaml value.'
            ),
        ),
        DeclareLaunchArgument(
            'camera_info_url',
            default_value='',
            description=(
                'Path to a camera_info_manager-format calibration YAML; empty uses the '
                'packaged placeholder (config/wrist_camera_calibration.yaml).'
            ),
        ),
        DeclareLaunchArgument(
            'namespace', default_value='', description='ROS namespace for this arm'
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
