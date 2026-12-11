"""
Share controller-mode, planning and execution checks across MoveIt launch tests.

The checks every MoveIt launch test shares: the stack comes up in `moveit` mode at the start
pose, a joint goal and every named state plan and execute. A mixin, not a TestCase, so pytest only
collects it through the subclasses; each file supplies its own generate_test_description() and
sets NODE_NAME, REQUIRED_STATES, ABSENT_STATES, VISIT and, when the arm does not start at zero,
START_STATE (the SO101 starts at its `rest` state, set by urdf_config.yaml's initial positions).
"""

from _moveit_support import (
    JOINT_GOAL,
    joint_positions,
    move_to,
    named_states,
    SETTLED_TOLERANCE,
    state_validity,
)
from launch_test_support import controller_states, make_node

SUCCESS = 1
MOVEIT_MODE = {
    'arm_trajectory_controller': 'active',
    'gripper_controller': 'active',
    'so_arm_controller': 'inactive',
    'forward_position_controller': 'inactive',
}


class MoveItBasics:
    NODE_NAME = 'test_moveit'
    START_STATE = 'zero'
    REQUIRED_STATES = set()
    ABSENT_STATES = set()
    VISIT = ()

    @classmethod
    def setUpClass(cls):
        cls._node = make_node(cls.NODE_NAME)

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_00_moveit_mode_and_initial_state_matches_start_pose_and_is_valid(self):
        states = controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        for name, state in MOVEIT_MODE.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')
        _, start = named_states(self._node)[self.START_STATE]
        measured = joint_positions(self._node, settle=0.3)
        for joint, value in start.items():
            self.assertAlmostEqual(measured[joint], value, delta=SETTLED_TOLERANCE, msg=joint)
        validity = state_validity(self._node, measured)
        self.assertTrue(validity.valid, validity.contacts)

    def test_joint_goal_is_planned_and_executed(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        self.assertEqual(move_to(self._node, 'manipulator', JOINT_GOAL), SUCCESS)
        now = joint_positions(self._node, settle=2.5)
        for joint, target in JOINT_GOAL.items():
            self.assertAlmostEqual(now[joint], target, delta=SETTLED_TOLERANCE, msg=joint)

    def test_named_states_plan_and_execute(self):
        controller_states(self._node, MOVEIT_MODE, timeout=90.0)
        states = named_states(self._node)
        self.assertTrue(self.REQUIRED_STATES <= set(states), states.keys())
        for absent in self.ABSENT_STATES:
            self.assertNotIn(absent, states)
        for name in self.VISIT:
            group, joints = states[name]
            self.assertEqual(move_to(self._node, group, joints), SUCCESS, f'state {name!r}')
            now = joint_positions(self._node, settle=2.5)
            for joint, target in joints.items():
                self.assertAlmostEqual(
                    now[joint], target, delta=SETTLED_TOLERANCE, msg=f'{name}: {joint}'
                )
            validity = state_validity(self._node, now)
            self.assertTrue(validity.valid, f'{name}: {validity.contacts}')
