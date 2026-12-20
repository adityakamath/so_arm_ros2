#!/usr/bin/env python3
"""
Node-level unit tests for teleop_ik_node.TeleopIkNode's pure-logic pieces.

Reach clamping and twist integration, plus one real-construction smoke test
(TestRealConstruction) that exercises the actual __init__ via its parameter_overrides
passthrough - the class of test that would catch a bug like joint_state_switch_node's own
once-undefined _own_switch_cb/_on_observed_event, which the __new__()-double below can't see.

For the pure-logic tests below, TeleopIkNode requires 'end_effector_link' with no default;
rather than pay a full real construction for every test case, it's built via
__new__()/Node.__init__() directly.
"""

import itertools

# Must be this file's first non-stdlib import - teleop_ik_node transitively imports
# utilities.kinematics, which needs pinocchio's numpy 1.x ABI; geometry_msgs.msg (below)
# already pulls in the wrong (user-site, numpy 2.x) one if imported first. See conftest.py.
from so_arm_control.teleop_ik_node import TeleopIkNode

# isort: split

from geometry_msgs.msg import TwistStamped  # noqa: I100 - native ABI initialization runs first
import pytest
from rclpy.duration import Duration
from rclpy.node import Node as RclpyNode
from rclpy.parameter import Parameter

_name_counter = itertools.count()


class TestRealConstruction:

    def test_constructs_without_error(self):
        node = TeleopIkNode(
            parameter_overrides=[
                Parameter('end_effector_link', Parameter.Type.STRING, 'end_effector_link'),
            ]
        )
        node.destroy_node()

    def test_six_dof_solves_and_limits_the_new_joint(self):
        node = TeleopIkNode(
            parameter_overrides=[
                Parameter('end_effector_link', Parameter.Type.STRING, 'end_effector_link'),
                Parameter('6dof', Parameter.Type.BOOL, True),
            ]
        )
        try:
            assert node._joint_names[-2:] == ['wrist_yaw_joint', 'wrist_roll_joint']
            assert len(node._all_joint_names) == 7
            assert node._limiter.joint_names == node._all_joint_names
        finally:
            node.destroy_node()


def _make_node():
    node = TeleopIkNode.__new__(TeleopIkNode)
    RclpyNode.__init__(node, f'test_teleop_ik_{next(_name_counter)}')
    node._position = [0.2, 0.0, 0.2]
    node._target_roll = 0.0
    node._target_max_reach = None
    node._last_twist_time = None
    node._motion_requested = False
    node._estop_active = False
    node._own_input_name = 'ik'
    node._active_input = 'ik'
    node._gripper_joint = 'gripper_joint'
    node._gripper_limit = None
    node._gripper_raw = None
    node._current_effort = None
    node._effort_gain = 0.0
    node._gripper_open_fraction = 0.5
    return node


@pytest.fixture
def node():
    n = _make_node()
    yield n
    n.destroy_node()


class TestClampPositionToReach:

    def test_within_reach_is_untouched(self, node):
        node._position = [0.1, 0.0, 0.0]
        node._target_max_reach = 0.45
        node._clamp_position_to_reach()
        assert node._position == [0.1, 0.0, 0.0]

    def test_beyond_reach_is_scaled_down_preserving_direction(self, node):
        node._position = [1.0, 0.0, 0.0]
        node._target_max_reach = 0.45
        node._clamp_position_to_reach()
        assert node._position[0] == pytest.approx(0.45)
        assert node._position[1] == pytest.approx(0.0)
        assert node._position[2] == pytest.approx(0.0)

    def test_diagonal_direction_preserved(self, node):
        node._position = [3.0, 4.0, 0.0]  # distance 5.0
        node._target_max_reach = 1.0
        node._clamp_position_to_reach()
        distance = sum(c * c for c in node._position) ** 0.5
        assert distance == pytest.approx(1.0)
        assert node._position[0] / node._position[1] == pytest.approx(3.0 / 4.0)


class TestOnTwistIntegration:

    @pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
    def test_bad_twist_does_not_poison_target(self, node, bad):
        node._last_twist_time = node.get_clock().now() - Duration(seconds=0.1)
        before = list(node._position)
        node._on_twist(self._twist(vx=bad))
        assert node._position == before
        node._on_gripper_teleop(type('Input', (), {'data': bad})())
        assert node._gripper_raw is None

    def _twist(self, vx=0.0, vy=0.0, vz=0.0, wx=0.0):
        msg = TwistStamped()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = vx, vy, vz
        msg.twist.angular.x = wx
        return msg

    def test_first_twist_only_sets_last_twist_time(self, node):
        """No prior _last_twist_time -> integrates nothing yet, just starts the clock."""
        start_position = list(node._position)
        node._on_twist(self._twist(vx=1.0))
        assert node._position == start_position
        assert node._last_twist_time is not None

    def test_integrates_velocity_over_dt(self, node):
        node._last_twist_time = node.get_clock().now() - Duration(seconds=0.1)
        node._on_twist(self._twist(vx=1.0, vy=0.5))
        # dt ~= 0.1s (small wall-clock variance from the subtraction above to the call itself).
        assert node._position[0] == pytest.approx(0.2 + 0.1, abs=0.02)
        assert node._position[1] == pytest.approx(0.0 + 0.05, abs=0.01)

    def test_stale_gap_over_half_second_is_not_integrated(self, node):
        """Dt >= 0.5s (e.g. deadman released and re-pressed later) must not jump the target."""
        node._last_twist_time = node.get_clock().now() - Duration(seconds=1.0)
        start_position = list(node._position)
        node._on_twist(self._twist(vx=1.0))
        assert node._position == start_position

    @pytest.mark.parametrize('stop', ['not_active', 'estop'])
    def test_the_stick_does_not_move_the_target_when_ik_is_not_in_control(self, node, stop):
        if stop == 'estop':
            node._estop_active = True
        else:
            node._active_input = 'none'
        node._last_twist_time = node.get_clock().now() - Duration(seconds=0.1)
        start_position = list(node._position)
        node._on_twist(self._twist(vx=1.0, vy=1.0, vz=1.0, wx=1.0))
        assert node._position == start_position
        assert node._target_roll == 0.0
        assert node._motion_requested is False
        assert node._last_twist_time is None

    def test_applies_reach_clamp_after_integrating(self, node):
        node._position = [0.4, 0.0, 0.0]
        node._target_max_reach = 0.45
        node._last_twist_time = node.get_clock().now() - Duration(seconds=0.2)
        node._on_twist(self._twist(vx=1.0))  # would integrate to ~0.6, past the 0.45 clamp
        distance = sum(c * c for c in node._position) ** 0.5
        assert distance <= 0.45 + 1e-6


class TestComputeGripperTarget:
    """gripper_joint is folded into teleop_ik_node's own output - see _on_timer."""

    def test_no_limit_yet_returns_none(self, node):
        node._gripper_limit = None
        node._gripper_raw = 0.5
        assert node._compute_gripper_target() is None

    def test_no_raw_yet_returns_none(self, node):
        node._gripper_limit = (-1.0, 1.0)
        node._gripper_raw = None
        assert node._compute_gripper_target() is None

    def test_raw_value_remaps_into_limit(self, node):
        # _compute_gripper_target calls _remap(raw, lower, upper) - standard contract, so
        # raw=+1.0 maps to the upper limit.
        node._gripper_limit = (-1.0, 1.0)
        node._gripper_raw = 1.0
        assert node._compute_gripper_target() == pytest.approx(1.0)

    def test_released_raw_value_remaps_to_midpoint_not_lower_limit(self, node):
        # Open (released) target is the midpoint between lower and upper, not the
        # full-open mechanical limit.
        node._gripper_limit = (-1.0, 1.0)
        node._gripper_raw = -1.0
        assert node._compute_gripper_target() == pytest.approx(0.0)

    def test_open_fraction_zero_releases_to_the_lower_limit(self, node):
        # The parallel gripper (pgripper:=true) is fully open at its lower limit.
        node._gripper_limit = (0.0, 2.17)
        node._gripper_open_fraction = 0.0
        node._gripper_raw = -1.0
        assert node._compute_gripper_target() == pytest.approx(0.0)
        node._gripper_raw = 1.0
        assert node._compute_gripper_target() == pytest.approx(2.17)
        node._gripper_raw = 0.0
        assert node._compute_gripper_target() == pytest.approx(1.085)

    @pytest.mark.parametrize('override, expected', ((None, 0.5), (0.0, 0.0)))
    def test_open_fraction_parameter_defaults_to_the_midpoint(self, override, expected):
        parameters = [Parameter('end_effector_link', Parameter.Type.STRING, 'end_effector_link')]
        if override is not None:
            parameters.append(Parameter('gripper_open_fraction', Parameter.Type.DOUBLE, override))
        node = TeleopIkNode(parameter_overrides=parameters)
        try:
            assert node._gripper_open_fraction == expected
        finally:
            node.destroy_node()

    def test_effort_gain_disabled_by_default_ignores_current_effort(self, node):
        node._gripper_limit = (-1.0, 1.0)
        node._gripper_raw = 1.0  # -> target 1.0 (upper)
        node._current_effort = 5.0  # would retreat the target if effort_gain were nonzero
        assert node._compute_gripper_target() == pytest.approx(1.0)

    def test_effort_gain_enabled_retreats_target(self, node):
        node._gripper_limit = (-1.0, 1.0)
        node._effort_gain = 0.1
        node._gripper_raw = 1.0  # -> target 1.0 (upper) before the effort-gain retreat below
        node._current_effort = 5.0
        # target - effort_gain * current_effort = 1.0 - 0.1*5.0 = 0.5
        assert node._compute_gripper_target() == pytest.approx(0.5)


class TestStartupHold:

    @pytest.mark.parametrize('six_dof', [False, True])
    def test_idle_teleop_holds_seed_and_requires_feedback_before_solving(self, six_dof):
        from unittest.mock import Mock

        from sensor_msgs.msg import JointState

        node = TeleopIkNode(
            parameter_overrides=[
                Parameter('end_effector_link', Parameter.Type.STRING, 'end_effector_link'),
                Parameter('6dof', Parameter.Type.BOOL, six_dof),
            ]
        )
        try:
            node._ik = Mock()
            node._ik.fk_position.return_value = (0.2, 0.0, 0.2)
            published = []
            node._joint_pub.publish = published.append
            node._on_timer()
            assert not published
            node._ik.solve.assert_not_called()
            node._on_joint_states(JointState(name=['wrist_roll_joint'], position=[0.2]))
            node._on_timer()
            assert not node._seeded_from_fk
            assert not published
            initial = {name: 0.1 * index for index, name in enumerate(node._all_joint_names)}
            feedback = JointState(name=list(initial), position=list(initial.values()))
            node._on_joint_states(feedback)
            node._on_timer()
            assert dict(zip(published[-1].name, published[-1].position)) == initial
            node._ik.solve.assert_not_called()
            node._on_twist(TwistStamped())  # zero/deadman input must not align the wrist
            node._on_timer()
            node._ik.solve.assert_not_called()
            twist = TwistStamped()
            twist.twist.linear.x = 0.01
            node._ik.solve.return_value = dict(initial)
            node._on_twist(twist)
            node._on_timer()
            node._ik.solve.assert_called_once()
            node._estop_active = True
            node._on_timer()
            assert not node._motion_requested
            node._estop_active = False
            node._on_timer()
            node._ik.solve.assert_called_once()
        finally:
            node.destroy_node()


class TestIkFailureKeepsTheGripperLive:

    def _node(self, solution):
        from types import SimpleNamespace
        from unittest.mock import MagicMock

        node = _make_node()
        arm = ['shoulder_pan_joint', 'wrist_roll_joint']
        node._parent_frame = node._default_parent_frame = 'base_link'
        node._target_frame = 'target'
        node._default_orientation = [0.0, 0.0, 0.0]
        node._tf_broadcaster = MagicMock()
        node._seeded_from_fk = True
        node._frame_warned = False
        node._motion_requested = True
        node._good_target = None
        node._joint_names = arm
        node._all_joint_names = [*arm, 'gripper_joint']
        node._gripper_limit = (0.0, 1.0)
        node._gripper_raw = 1.0
        node._ik = MagicMock()
        node._ik.solve.return_value = solution
        node._joint_pub = MagicMock()
        current = dict(zip(node._all_joint_names, (0.1, 0.2, 0.0)))
        node._limiter = SimpleNamespace(
            current_state=lambda: current,
            solve_warm_start=lambda state: state,
            kinematic_limit=lambda target, state: target,
            prev_solution={'shoulder_pan_joint': 0.3, 'wrist_roll_joint': 0.4},
        )
        return node

    def test_a_failed_solve_holds_the_arm_and_still_publishes_the_gripper(self):
        node = self._node(solution=None)
        try:
            node._on_timer()
            msg = node._joint_pub.publish.call_args.args[0]
            command = dict(zip(msg.name, msg.position))
            assert command['shoulder_pan_joint'] == 0.3
            assert command['wrist_roll_joint'] == 0.4
            assert command['gripper_joint'] == pytest.approx(1.0)
        finally:
            node.destroy_node()

    def test_a_failed_solve_puts_the_target_back_on_the_last_solved_one(self):
        node = self._node(solution=None)
        node._good_target = ([0.1, 0.0, 0.2], 0.3)
        node._position = [0.5, 0.0, 0.2]  # the stick pushed it out of reach
        node._target_roll = 1.0
        try:
            node._on_timer()
            assert node._position == [0.1, 0.0, 0.2]
            assert node._target_roll == 0.3
            node._ik.solve.return_value = {'shoulder_pan_joint': 0.0, 'wrist_roll_joint': 0.0}
            node._position = [0.2, 0.0, 0.2]
            node._on_timer()
            assert node._good_target == ([0.2, 0.0, 0.2], 0.3)
        finally:
            node.destroy_node()

    def test_a_failed_solve_without_a_measured_state_publishes_nothing(self):
        node = self._node(solution=None)
        node._limiter.current_state = lambda: None
        try:
            node._on_timer()
            node._joint_pub.publish.assert_not_called()
        finally:
            node.destroy_node()

    def test_an_inactive_node_publishes_the_measured_pose_as_a_heartbeat(self):
        node = self._node(solution=None)
        node._active_input = 'none'  # not the forwarded input: it follows the arm
        try:
            node._on_timer()
            msg = node._joint_pub.publish.call_args.args[0]
            command = dict(zip(msg.name, msg.position))
            assert command == {
                'shoulder_pan_joint': 0.1,
                'wrist_roll_joint': 0.2,
                'gripper_joint': 0.0,
            }
        finally:
            node.destroy_node()
