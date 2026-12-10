#!/usr/bin/env python3
"""
Run shared MoveIt planning and execution checks for the SO100.

test_moveit_launch.py for the SO100: control (mock STS hardware) and move_group next to each
other, `model:=so100`. The SO100 has different joint limits, collision geometry, SRDF and named
states from the SO101, and no wrist camera.

- the launch file switches the control stack into `moveit` controller mode by itself
- a joint-space goal is planned by OMPL and executed through arm_trajectory_controller
- the SRDF's named states (zero, ready, and the gripper's open/closed) plan and execute. Planning
  starts from all zeros, where base_link and upper_arm_link overlap; the SRDF must disable that
  pair or MoveIt refuses the start state.

The execution-path checks that do not depend on the arm (stalled, cancelled, e-stopped and
unavailable-controller executions) run once, in test_moveit_launch.py. Skipped without MoveIt
installed.
"""

import signal
import unittest

from _moveit_cases import MOVEIT_MODE, MoveItBasics
from _moveit_support import (
    description,
    known_moveit_shutdown_issue,
    mock_planning_samples,
    planning_only_and_rejected_goals,
    planning_with_obstacle,
    reachable_ik_round_trip,
    require_moveit,
)
from launch_test_support import controller_states
import launch_testing
import pytest

require_moveit()


@pytest.mark.launch_test
def generate_test_description():
    return description(model='so100')


class TestMoveItStackSo100(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit_so100'
    REQUIRED_STATES = {'zero', 'ready', 'open', 'closed'}
    ABSENT_STATES = {'rest'}  # Only the SO101 defines a rest state.
    # Gripper first, then out of the start pose and back into it.
    VISIT = ('closed', 'open', 'ready', 'zero', 'ready', 'zero')

    def test_plan_only_and_invalid_goals_do_not_move_the_arm(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        planning_only_and_rejected_goals(self._node, 'so100')

    def test_reachable_and_unreachable_ik(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        reachable_ik_round_trip(self._node)

    def test_repeated_scaled_planning(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        mock_planning_samples(self._node)

    def test_repeated_planning_with_obstacle(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        planning_with_obstacle(self._node)


@launch_testing.post_shutdown_test()
class TestMoveGroupShutdown(unittest.TestCase):

    def test_move_group_exits_cleanly(self, proc_info, proc_output):
        processes = [
            p for p in proc_info.processes() if p.process_details['name'].startswith('move_group-')
        ]
        self.assertEqual(len(processes), 1)
        code = proc_info[processes[0]].returncode
        output = b''.join(e.text for e in proc_output[processes[0]]).decode(errors='replace')
        issue = known_moveit_shutdown_issue(code, output)
        if issue:
            self.skipTest(issue)
        self.assertIn(code, (0, -signal.SIGINT))
