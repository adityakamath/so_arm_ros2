#!/usr/bin/env python3
"""
Validate droop-compensator profiles, controller wiring and URDF limits.

droop_compensator.yaml (the per-arm values) against control.yaml (the controller's wiring) and the
URDF limits: every model/hardware block is complete and sane, and the compensator only ever
touches the three joints control.launch.py fills it for.
"""

import os
import re

from so_arm_control.utilities import load_urdf_config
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


def test_every_model_and_hardware_type_has_a_complete_block_inside_the_urdf_limits():
    assert set(DROOP) == {'so101', 'so100'}
    for model in DROOP:
        assert set(DROOP[model]) == {'real', 'mujoco', 'mock'}
    for model, hardware in BLOCKS:
        block = DROOP[model][hardware]
        assert isinstance(block['enabled'], bool)
        for key in _LIST_KEYS:
            assert len(block[key]) == len(_DROOP_JOINTS), (model, hardware, key)
        assert all(k > 0 for k in block['k_eff'])
        for key in ('command_min', 'command_max'):
            if key in block:
                assert len(block[key]) == len(_DROOP_JOINTS), (model, hardware, key)
    for model, hardware in RANGED:  # the command range is ordered and inside the URDF limits
        block = DROOP[model][hardware]
        limits = load_urdf_config(os.path.join(_DESC, 'config', 'urdf_config.yaml'), model)
        for joint, low, high in zip(_DROOP_JOINTS, block['command_min'], block['command_max']):
            assert low < high, joint
            assert limits[f'{joint}_lower'] <= low and high <= limits[f'{joint}_upper'], joint


def test_only_the_shipped_so101_fit_is_enabled_and_limited_to_the_validated_range():
    real = DROOP['so101']['real']
    assert real['enabled']
    # between the rest and ready named states, where the fit was validated
    assert real['command_min'] == [0.5, -1.55, -0.99]
    assert real['command_max'] == [1.72, 0.5, 0.5]
    assert not DROOP['so101']['mock']['enabled']  # unfitted blocks do not alter commands
    assert all(not DROOP['so100'][h]['enabled'] for h in ('real', 'mujoco', 'mock'))


def test_control_yaml_and_the_launch_compensate_exactly_the_joints_the_fit_covers():
    control = _yaml(_PKG, 'config', 'control.yaml')['/**/droop_compensator']['ros__parameters']
    assert control['compensated_joints'] == [f'{j}_joint' for j in _DROOP_JOINTS]
    assert set(control['compensated_joints']) <= set(control['joints'])
    assert control['offset_slew_rate'] > 0 and control['max_offset'] > 0
    with open(os.path.join(_PKG, 'launch', 'control.launch.py')) as f:
        match = re.search(r'DROOP_JOINTS = \(([^)]*)\)', f.read())
    assert [j.strip(" '") for j in match.group(1).split(',')] == _DROOP_JOINTS
