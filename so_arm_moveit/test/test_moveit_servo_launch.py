#!/usr/bin/env python3
"""
Test Servo joint jogging with mock hardware, namespace and camera-model variants.

launch_testing integration test for so_arm_moveit's `servo:=true` without the wrist camera: the
launch file puts the stack into `servo` controller mode and a joint jog sent to Servo moves the
arm through forward_position_controller, for both models, under a namespace, and with the SO101's
wrist camera model (where Servo's collision monitor once held the arm at a standstill, because the
moving jaw sits 1.3-2.0 mm from the camera mount, inside `self_collision_proximity_threshold`;
so101_srdf_extras.xml now disables that pair). The shared body is in _servo_cases.py.

Only joint jog is tested - Servo's Cartesian twist/pose commands do not work on a 5-joint group
(upstream MoveIt bug; see the package README). The mock arm never moves on its own and Servo will
not start its loop until it sees a joint state change, so the test nudges one joint first.
Skipped without MoveIt and moveit_servo installed.
"""

import unittest

from _moveit_support import description, require_moveit
from _servo_cases import ServoCases
import launch_testing
import pytest

require_moveit('moveit_servo')


@pytest.mark.launch_test
@launch_testing.parametrize(
    'model,namespace,camera',
    [
        ('so100', '', 'false'),
        ('so101', '', 'false'),
        ('so101', 'leader', 'false'),
        ('so101', '', 'true'),
    ],
)
def generate_test_description(model, namespace, camera):
    return description(servo=True, wrist_camera_urdf=camera, model=model, namespace=namespace)


class TestServoStack(ServoCases, unittest.TestCase):
    pass
