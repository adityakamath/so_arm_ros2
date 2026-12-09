"""Geometry regressions for the added wrist; optional offline mesh checker."""

import math
from pathlib import Path

import pytest


@pytest.fixture(scope='module')
def checker():
    pytest.importorskip('coal')
    pytest.importorskip('numpy')
    from wrist_clearance import WristClearance

    return WristClearance(Path(__file__).resolve().parents[1] / 'urdf/so101/so101_6dof.urdf')


def test_added_servo_hits_forearm_at_old_flex_limit_but_clears_new_limit(checker):
    angles = {'wrist_yaw_joint': math.radians(60), 'wrist_flex_joint': math.radians(95)}
    collisions = checker.collisions(angles)
    assert any('lower_arm_link' in pair[0] and 'wrist_yaw_link' in pair[1] for pair in collisions)
    angles['wrist_flex_joint'] = math.radians(80)
    assert checker.collisions(angles) == []


def test_wrist_brackets_collide_beyond_the_new_yaw_limit(checker):
    assert checker.collisions({'wrist_yaw_joint': math.radians(90)})
    assert checker.collisions({'wrist_yaw_joint': math.radians(70)}) == []
