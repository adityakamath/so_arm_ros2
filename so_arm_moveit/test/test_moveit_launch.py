#!/usr/bin/env python3
"""
Test MoveIt planning and execution against the SO101 mock control stack.

launch_testing integration test for so_arm_moveit's move_group.launch.py next to a running
control stack (mock STS hardware, so101 with the wrist camera; test_moveit_variants_launch.py
covers it without):

- the launch file switches the control stack into `moveit` controller mode by itself
- a joint-space goal is planned by OMPL and executed through arm_trajectory_controller
- the SRDF's named states (zero, rest, ready, and the gripper's open/closed) plan and execute -
  `rest` is the folded pose, the one most likely to trip self-collision checking

Talks to /move_action, the action MoveIt's RViz panel uses. Skipped without MoveIt installed.
"""

import unittest

from _moveit_cases import MOVEIT_MODE, MoveItBasics
from _moveit_support import (
    benchmark_planning,
    description,
    interrupted_execution,
    mock_planning_samples,
    planning_only_and_rejected_goals,
    planning_with_obstacle,
    pose_goal_is_planned_and_executed,
    reachable_ik_round_trip,
    require_moveit,
    stalled_execution,
    unavailable_execution_controller,
)
from launch_test_support import controller_states
import pytest

require_moveit()


@pytest.mark.launch_test
def generate_test_description():
    return description()


class TestMoveItStack(MoveItBasics, unittest.TestCase):
    NODE_NAME = 'test_moveit'
    START_STATE = 'rest'
    REQUIRED_STATES = {'zero', 'rest', 'ready', 'open', 'closed'}
    # Leave the rest start pose, visit ready, then unfold and exercise the gripper.
    VISIT = ('ready', 'rest', 'zero', 'rest', 'ready', 'rest', 'closed', 'open')

    def test_plan_only_and_invalid_goals_do_not_move_the_arm(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        planning_only_and_rejected_goals(self._node, 'so101')

    def test_pose_goal_is_planned_and_executed(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        pose_goal_is_planned_and_executed(self._node)

    def test_reachable_and_unreachable_ik(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        reachable_ik_round_trip(self._node)

    def test_planning_benchmark(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        benchmark_planning(self._node)

    def test_repeated_scaled_planning(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        mock_planning_samples(self._node)

    def test_repeated_planning_with_obstacle(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        planning_with_obstacle(self._node)

    def test_unavailable_controller_rejects_execution_and_recovers(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        unavailable_execution_controller(self._node)

    def test_stalled_execution_reports_control_failure(self):
        from moveit_msgs.msg import MoveItErrorCodes

        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        for delta in (0.4, 0.12):
            self.assertEqual(
                stalled_execution(self._node, delta=delta),
                MoveItErrorCodes.CONTROL_FAILED,
                f'stalled move of {delta} rad',
            )

    def test_cancel_during_execution_stops_the_arm(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        interrupted_execution(self._node)

    def test_emergency_stop_during_execution_aborts_the_move(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        interrupted_execution(self._node, emergency_stop=True)
