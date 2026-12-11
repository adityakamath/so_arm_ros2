#!/usr/bin/env python3
"""
Validate droop-compensator profiles, controller wiring and URDF limits.

droop_compensator.yaml (the per-arm values) against control.yaml (the controller's wiring) and the
URDF limits: every model/hardware block is complete and sane, and the compensator only ever
touches the three joints control.launch.py fills it for.
"""

import os
import re

import pytest
import yaml

_PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_DESC = os.path.join(os.path.dirname(_PKG), 'so_arm_description')
_DROOP_JOINTS = ['shoulder_lift', 'elbow_flex', 'wrist_flex']
_LIST_KEYS = ('k_eff', 'friction_offset', 'bias')


def _yaml(*path):
    with open(os.path.join(*path)) as f:
        return yaml.safe_load(f)


DROOP = _yaml(_PKG, 'config', 'droop_compensator.yaml')
BLOCKS = [(m, h) for m in ('so101', 'so100') for h in ('real', 'mujoco', 'mock')]
RANGED = [(m, h) for m, h in BLOCKS if 'command_min' in DROOP[m][h]]


def test_every_model_and_hardware_type_has_a_block():
    assert set(DROOP) == {'so101', 'so100'}
    for model in DROOP:
        assert set(DROOP[model]) == {'real', 'mujoco', 'mock'}


@pytest.mark.parametrize('model, hardware', BLOCKS)
def test_block_has_one_value_per_compensated_joint(model, hardware):
    block = DROOP[model][hardware]
    assert isinstance(block['enabled'], bool)
    for key in _LIST_KEYS:
        assert len(block[key]) == len(_DROOP_JOINTS), key
    assert all(k > 0 for k in block['k_eff'])
    for key in ('command_min', 'command_max'):
        if key in block:
            assert len(block[key]) == len(_DROOP_JOINTS), key


@pytest.mark.parametrize('model, hardware', RANGED)
def test_command_range_is_ordered_and_inside_the_urdf_limits(model, hardware):
    block = DROOP[model][hardware]
    limits = _yaml(_DESC, 'config', 'urdf_config.yaml')
    for joint, low, high in zip(_DROOP_JOINTS, block['command_min'], block['command_max']):
        assert low < high, joint
        assert limits[f'{joint}_lower'] <= low and high <= limits[f'{joint}_upper'], joint


def test_the_shipped_so101_fit_is_enabled_and_limited_to_the_validated_range():
    real = DROOP['so101']['real']
    assert real['enabled']
    # between the rest and ready named states, where the fit was validated
    assert real['command_min'] == [0.5, -1.55, -0.99]
    assert real['command_max'] == [1.72, 0.5, 0.5]


def test_unfitted_blocks_do_not_alter_commands():
    assert not DROOP['so101']['mock']['enabled']
    assert all(not DROOP['so100'][h]['enabled'] for h in ('real', 'mujoco', 'mock'))


def test_control_yaml_compensates_exactly_the_joints_the_fit_covers():
    control = _yaml(_PKG, 'config', 'control.yaml')['/**/droop_compensator']['ros__parameters']
    assert control['compensated_joints'] == [f'{j}_joint' for j in _DROOP_JOINTS]
    assert set(control['compensated_joints']) <= set(control['joints'])
    assert control['offset_slew_rate'] > 0 and control['max_offset'] > 0


def test_launch_fills_the_same_joints_in_the_same_order():
    with open(os.path.join(_PKG, 'launch', 'control.launch.py')) as f:
        match = re.search(r'DROOP_JOINTS = \(([^)]*)\)', f.read())
    assert [j.strip(" '") for j in match.group(1).split(',')] == _DROOP_JOINTS


def test_motion_controllers_command_the_arm_through_the_compensator_but_not_the_gripper():
    control = _yaml(_PKG, 'config', 'control.yaml')
    arm = [
        f'droop_compensator/{j}_joint'
        for j in ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll')
    ]
    assert control['/**/so_arm_controller']['ros__parameters']['command_joints'] == arm + [
        'gripper_joint'
    ]
    assert control['/**/arm_trajectory_controller']['ros__parameters']['command_joints'] == arm
    assert control['/**/forward_position_controller']['ros__parameters']['joints'] == arm
