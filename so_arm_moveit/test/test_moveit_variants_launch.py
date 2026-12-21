#!/usr/bin/env python3
"""
Test MoveIt's fallback solver and camera-model launch variants.

test_moveit_launch.py's shared checks (mode, rest start pose, joint goal, named states) for the
launch variants, both in one launch because the options are independent: the fallback IK solver
(`kinematics_solver:=kdl`, so the flag keeps working) and the SO101 without the wrist camera
mount (`wrist_camera_urdf:=false`). Skipped without MoveIt installed.
"""

import unittest

from _moveit_cases import MoveItBasics
from _moveit_support import description, require_moveit
import pytest

require_moveit()


@pytest.mark.launch_test
def generate_test_description():
    # The two options are independent, so one launch covers both.
    return description(kinematics_solver='kdl', wrist_camera_urdf='false')


class TestMoveItStackVariants(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit_variants'
    START_STATE = 'rest'
    REQUIRED_STATES = {'zero', 'rest', 'ready', 'open', 'closed'}
    VISIT = ('ready', 'rest', 'zero', 'rest', 'ready', 'rest', 'closed', 'open')
