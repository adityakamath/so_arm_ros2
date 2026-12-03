#!/usr/bin/env python3
"""
test_moveit_launch.py's shared checks (mode, zero start pose, joint goal, named states) with the
fallback IK solver, `kinematics_solver:=kdl`, so the flag keeps working. Skipped without MoveIt
installed.
"""

import unittest

from _moveit_cases import MoveItBasics
from _moveit_support import description, require_moveit
import pytest

require_moveit()


@pytest.mark.launch_test
def generate_test_description():
    return description(kinematics_solver='kdl')


class TestMoveItStackWithKdl(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit_kdl'
    REQUIRED_STATES = {'zero', 'rest', 'ready', 'open', 'closed'}
    VISIT = ('ready', 'rest', 'zero')
