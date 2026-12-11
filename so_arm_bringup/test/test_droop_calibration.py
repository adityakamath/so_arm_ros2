#!/usr/bin/env python3
"""
Test droop_calibration.launch.py.

No stack and no hardware: it passes only arguments follower.launch.py declares, exposes the
calibration settings and starts the node.
"""

import importlib.util
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch_ros.actions import Node

_LAUNCH_DIR = Path(__file__).resolve().parents[1] / 'launch'


def _load_launch(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), _LAUNCH_DIR / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _declared_arguments(description):
    return {a.name for a in description.entities if isinstance(a, DeclareLaunchArgument)}


def test_launch_file_declares_every_argument_it_forwards_and_exposes_the_calibration_settings():
    module = _load_launch('droop_calibration.launch.py')
    description = module.generate_launch_description()
    declared = _declared_arguments(description)
    assert {'serial_port', 'rounds', 'verify_rounds', 'fractions', 'apply', 'min_improvement',
            'rollback_on_failure', 'output_dir'} <= declared
    assert declared == set(module.STACK_ARGUMENTS) | set(module.NODE_ARGUMENTS)


def test_launch_file_forwards_only_arguments_follower_launch_declares():
    droop = _load_launch('droop_calibration.launch.py')
    follower = _load_launch('follower.launch.py')
    follower_declared = _declared_arguments(follower.generate_launch_description())
    assert set(droop.STACK_ARGUMENTS) <= follower_declared


def test_launch_file_starts_the_stack_and_the_node_and_stops_when_the_node_ends():
    description = _load_launch('droop_calibration.launch.py').generate_launch_description()
    entities = description.entities
    assert any(isinstance(e, IncludeLaunchDescription) for e in entities)
    nodes = [e for e in entities if isinstance(e, Node)]
    assert len(nodes) == 1
    assert any(isinstance(e, RegisterEventHandler) for e in entities)


def test_launch_defaults_leave_the_camera_driver_off_and_the_compensator_fit_on():
    module = _load_launch('droop_calibration.launch.py')
    assert module.STACK_ARGUMENTS['wrist_camera'][0] == 'false'
    assert module.STACK_ARGUMENTS['wrist_camera_urdf'][0] == 'true'
    assert module.NODE_ARGUMENTS['apply'][0] == 'true'
    assert module.NODE_ARGUMENTS['rollback_on_failure'][0] == 'true'
