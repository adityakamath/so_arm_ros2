#!/usr/bin/env python3
"""
launch_testing integration test for so_arm_moveit under a namespace (control and MoveIt both
launched with namespace:=leader): move_group, the controller-mode switch (which has to address
/leader/controller_manager) and planning/execution through /leader/move_action all work.

The RViz panel's own namespace handling (three display properties) is not covered here - it needs
a display; see the Namespacing section of the package README. Skipped without MoveIt installed.
"""

import os
import re
import signal
import unittest

from _moveit_support import (
    description, joint_positions, known_moveit_shutdown_issue, move_to, named_states,
    require_moveit, SETTLED_TOLERANCE,
)
import launch_testing
import pytest
from so_arm_control.so_arm_utils.launch_test_support import controller_states, make_node

require_moveit()

NAMESPACE = 'leader'
SUCCESS = 1
MOVEIT_MODE = {
    'arm_trajectory_controller': 'active', 'gripper_controller': 'active',
    'so_arm_controller': 'inactive', 'forward_position_controller': 'inactive',
}


@pytest.mark.launch_test
@launch_testing.parametrize('stop_target', ['launch', 'move_group'])
def generate_test_description(stop_target):
    return description(namespace=NAMESPACE, separate_moveit=True)


class TestNamespacedMoveItStack(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_moveit_namespaced')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_launch_switches_to_moveit_mode_and_a_joint_goal_executes_under_the_namespace(self):
        states = controller_states(self._node, MOVEIT_MODE, namespace=NAMESPACE, timeout=90.0)
        for name, state in MOVEIT_MODE.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')
        goal = {
            'shoulder_pan_joint': 0.4, 'shoulder_lift_joint': 0.5, 'elbow_flex_joint': -0.5,
            'wrist_flex_joint': 0.3, 'wrist_roll_joint': 0.0,
        }
        self.assertEqual(move_to(self._node, 'manipulator', goal, namespace=NAMESPACE), SUCCESS)
        now = joint_positions(self._node, namespace=NAMESPACE, settle=2.5)
        for joint, target in goal.items():
            self.assertAlmostEqual(now[joint], target, delta=SETTLED_TOLERANCE, msg=joint)

    def test_gripper_state_executes_under_the_namespace(self):
        controller_states(self._node, MOVEIT_MODE, namespace=NAMESPACE, timeout=90.0)
        group, joints = named_states(self._node, namespace=NAMESPACE)['closed']
        self.assertEqual(move_to(self._node, group, joints, namespace=NAMESPACE), SUCCESS)
        now = joint_positions(self._node, namespace=NAMESPACE, settle=2.5)
        for joint, target in joints.items():
            self.assertAlmostEqual(now[joint], target, delta=SETTLED_TOLERANCE, msg=joint)

    def test_z_shutdown_restores_teleop_with_control_still_running(
            self, proc_info, proc_output, moveit_process, stop_target):
        if stop_target == 'launch':
            os.kill(moveit_process.process_details['pid'], signal.SIGINT)
        else:
            output = b''.join(event.text for event in proc_output[moveit_process]).decode(
                errors='replace')
            match = re.search(r'\[move_group-\d+\]: process started with pid \[(\d+)\]', output)
            self.assertIsNotNone(match, 'move_group PID was not reported by its launch')
            os.kill(int(match.group(1)), signal.SIGTERM)
        proc_info.assertWaitForShutdown(moveit_process, timeout=40.0)
        output = b''.join(event.text for event in proc_output[moveit_process]).decode(
            errors='replace')
        code = proc_info[moveit_process].returncode
        if not known_moveit_shutdown_issue(code, output):
            self.assertEqual(code, 0)
        expected = {
            'so_arm_controller': 'active', 'arm_trajectory_controller': 'inactive',
            'gripper_controller': 'inactive', 'forward_position_controller': 'inactive',
        }
        states = controller_states(self._node, expected, namespace=NAMESPACE, timeout=10.0)
        self.assertEqual({name: states.get(name) for name in expected}, expected)
