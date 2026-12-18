"""The wrist_camera and wrist_camera_urdf arguments must behave the same with pgripper:=true."""

import importlib.util
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest

ROOT = Path(__file__).resolve().parents[2]
CAMERA_LINKS = {
    'wrist_camera_mount_link',
    'wrist_camera_body_link',
    'wrist_camera_frame',
    'wrist_camera_optical_frame',
}


def _load(package, filename):
    spec = importlib.util.spec_from_file_location(
        'tested_launch', ROOT / package / 'launch' / filename
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _context(module, **arguments):
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(arguments)
    return context


def _nodes(module, context):
    captured = []
    real_node = module.Node

    def capture(*args, **kwargs):
        captured.append(kwargs)
        return real_node(*args, **kwargs)

    with patch.object(module, 'Node', capture):
        module.launch_setup(context)
    return captured


def _links(urdf):
    return {link.get('name') for link in ET.fromstring(urdf).findall('link')}


@pytest.mark.parametrize('camera', ['true', 'false'])
def test_control_and_moveit_urdfs_follow_wrist_camera_urdf(camera):
    arguments = {
        'model': 'so101',
        'pgripper': 'true',
        'use_mock': 'true',
        'wrist_camera_urdf': camera,
    }
    control = _load('so_arm_control', 'control.launch.py')
    manager = next(
        node
        for node in _nodes(control, _context(control, **arguments))
        if node['package'] == 'controller_manager' and node['executable'] == 'ros2_control_node'
    )
    value = manager['parameters'][0]['robot_description']
    context = _context(control, **arguments)
    urdf = value.evaluate(context) if hasattr(value, 'evaluate') else value
    moveit = _load('so_arm_moveit', 'move_group.launch.py')
    planner = next(
        node
        for node in _nodes(moveit, _context(moveit, **arguments))
        if node['package'] == 'moveit_ros_move_group'
    )
    for description in (urdf, planner['parameters'][0]['robot_description']):
        links = _links(description)
        assert 'gripper_pinion_link' in links
        assert (CAMERA_LINKS <= links) == (camera == 'true'), sorted(links)
        assert not (CAMERA_LINKS & links) or camera == 'true'


@pytest.mark.parametrize('launch_file', ['follower.launch.py'])  # teleop.launch.py includes it
@pytest.mark.parametrize(
    'wrist_camera, wrist_camera_urdf, expected',
    [
        ('true', 'true', True),
        ('true', 'false', False),
        ('false', 'true', False),
        ('false', 'false', False),
    ],
)
def test_the_camera_driver_is_gated_by_both_arguments_with_pgripper(
    launch_file, wrist_camera, wrist_camera_urdf, expected
):
    module = _load('so_arm_bringup', launch_file)
    context = _context(
        module,
        pgripper='true',
        wrist_camera=wrist_camera,
        wrist_camera_urdf=wrist_camera_urdf,
        ros2_control_hardware_type='real',
        use_mock='false',
        # the real-hardware pgripper gate lives in control.launch.py, not in this condition
        allow_unverified_hardware='true',
    )
    camera = [
        action
        for action in module.generate_launch_description().entities
        if isinstance(action, IncludeLaunchDescription)
        and 'wrist_camera.launch.py' in str(action.launch_description_source.location)
    ]
    assert len(camera) == 1
    assert camera[0].condition.evaluate(context) is expected
