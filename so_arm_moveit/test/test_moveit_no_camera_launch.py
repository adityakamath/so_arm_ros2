#!/usr/bin/env python3
"""
test_moveit_launch.py's shared checks (mode, zero start pose, joint goal, named states) for the
SO101 without the wrist camera mount (`wrist_camera_urdf:=false`). Skipped without MoveIt installed.
"""

import unittest

from _moveit_cases import MoveItBasics
from _moveit_support import description, require_moveit
import pytest

require_moveit()


@pytest.mark.launch_test
def generate_test_description():
    return description(wrist_camera_urdf='false')


class TestMoveItStackWithoutCamera(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit_no_camera'
    REQUIRED_STATES = {'zero', 'rest', 'ready', 'open', 'closed'}
    VISIT = ('ready', 'rest', 'zero', 'rest', 'ready', 'rest', 'closed', 'open')
