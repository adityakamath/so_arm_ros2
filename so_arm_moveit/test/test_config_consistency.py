"""
The config files of different packages must agree. Reads files only: no ROS, no hardware.

A limit wider than the real range is clipped by the hardware without a warning, and two copies of
the rest pose drift apart without one, so these checks compare the copies.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']


def _yaml(*parts):
    return yaml.safe_load(ROOT.joinpath(*parts).read_text())


def _urdf_config(model):
    config = _yaml('so_arm_description', 'config', 'urdf_config.yaml')
    return {**config, **config[model]}


def _named_states(model):
    # The extras are a fragment with several top-level elements.
    text = (ROOT / 'so_arm_moveit' / 'config' / f'{model}_srdf_extras.xml').read_text()
    root = ET.fromstring(f'<extras>{text}</extras>')
    return {
        state.get('name'): {j.get('name'): float(j.get('value')) for j in state.iter('joint')}
        for state in root.iter('group_state')
    }


@pytest.mark.parametrize('model', ['so100', 'so101'])
def test_every_named_state_is_inside_the_joint_limits(model):
    config = _urdf_config(model)
    for name, joints in _named_states(model).items():
        for joint, value in joints.items():
            short = joint.removesuffix('_joint')
            lower, upper = config[f'{short}_lower'], config[f'{short}_upper']
            assert lower <= value <= upper, (
                f'{model} {name}: {joint}={value} not in {lower}..{upper}'
            )


def test_the_start_pose_is_the_rest_named_state():
    # The two copies the comment in urdf_config.yaml says to change together.
    rest = _named_states('so101')['rest']
    config = _urdf_config('so101')
    for joint in ARM:
        assert rest[f'{joint}_joint'] == config[f'{joint}_initial_position'], joint


def test_the_arm_joints_are_the_same_in_moveit_and_in_the_controllers():
    moveit = _yaml('so_arm_moveit', 'config', 'moveit_controllers.yaml')
    control = _yaml('so_arm_control', 'config', 'control.yaml')
    expected = [f'{joint}_joint' for joint in ARM]
    manager = moveit['moveit_simple_controller_manager']
    assert manager['arm_trajectory_controller']['joints'] == expected
    arm_controller = control['/**/arm_trajectory_controller']['ros__parameters']
    assert arm_controller['joints'] == expected


def test_every_mode_controller_is_declared_in_control_yaml():
    modes = _yaml('so_arm_control', 'config', 'controller_modes.yaml')
    control = _yaml('so_arm_control', 'config', 'control.yaml')
    declared = set(control['/**/controller_manager']['ros__parameters'])
    for mode, controllers in modes['modes'].items():
        for controller in controllers:
            assert controller in declared, f'{mode}: {controller}'
    for controller in modes['always']:
        assert controller in declared, controller


def test_moveit_limits_cover_every_joint_of_the_arm_and_the_gripper():
    limits = _yaml('so_arm_moveit', 'config', 'joint_limits.yaml')['joint_limits']
    assert set(limits) == {f'{joint}_joint' for joint in [*ARM, 'gripper']}
