#!/usr/bin/env python3
"""
Test MoveIt's fallback solver and camera-model launch variants.

test_moveit_launch.py's shared checks (mode, rest start pose, joint goal, named states) for the
launch variants: the fallback IK solver (`kinematics_solver:=kdl`, so the flag keeps working) and
the SO101 without the wrist camera mount (`wrist_camera_urdf:=false`). Skipped without MoveIt
installed.
"""

import unittest

from _moveit_cases import MoveItBasics
from _moveit_support import description, require_moveit
import launch_testing
import pytest

require_moveit()


@pytest.mark.launch_test
@launch_testing.parametrize(
    'kinematics_solver,wrist_camera_urdf',
    [
        ('kdl', 'true'),
        ('pick_ik', 'false'),
    ],
)
def generate_test_description(kinematics_solver, wrist_camera_urdf):
    return description(kinematics_solver=kinematics_solver, wrist_camera_urdf=wrist_camera_urdf)


class TestMoveItStackVariants(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit_variants'
    START_STATE = 'rest'
    REQUIRED_STATES = {'zero', 'rest', 'ready', 'open', 'closed'}
    VISIT = ('ready', 'rest', 'zero', 'rest', 'ready', 'rest', 'closed', 'open')
