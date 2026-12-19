"""The leader watchdog: when the follower is sent back to rest, and when it follows again."""

from pathlib import Path
import re
import time
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticStatus
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_bringup.leader_watchdog_node import (
    fallback_pose,
    guard_summary,
    InputGuard,
    LeaderWatchdogNode,
    rest_positions,
)
from std_msgs.msg import Bool
import yaml

TIMEOUT, RESUME = 1.0, 2.0
ROOT = Path(__file__).resolve().parents[1]


def _feed(guard, start, stop, rate=0.1):
    """Deliver messages every `rate` s over [start, stop); return the last tick's answer."""
    t, lost = start, guard.lost
    while t < stop:
        guard.on_message(t)
        lost = guard.tick(t)
        t = round(t + rate, 6)
    return lost


def test_an_input_that_never_publishes_is_lost_after_the_timeout():
    """No leader, or no node on joint_commands_ext: the follower must go to rest."""
    guard = InputGuard(TIMEOUT, RESUME, start=0.0)
    assert not guard.tick(0.5)  # given the timeout to show up
    assert guard.tick(1.2)
    assert guard.tick(60.0)


def test_an_input_that_appears_late_is_followed_after_it_publishes_steadily():
    guard = InputGuard(TIMEOUT, RESUME, start=0.0)
    assert guard.tick(5.0)  # lost: never seen
    assert _feed(guard, 10.0, 11.5)  # publishing, but not for the resume time yet
    assert not _feed(guard, 11.5, 13.0)


def test_a_steady_input_is_never_lost():
    assert not _feed(InputGuard(TIMEOUT, RESUME), 0.0, 30.0)


def test_silence_longer_than_the_timeout_loses_the_input():
    guard = InputGuard(TIMEOUT, RESUME)
    _feed(guard, 0.0, 5.0)
    assert not guard.tick(5.0 + 0.9)  # a brief gap is tolerated
    assert guard.tick(5.0 + 1.2)
    assert guard.tick(5.0 + 30.0)  # and it stays lost while silent


def test_the_input_is_followed_again_only_after_it_publishes_steadily():
    guard = InputGuard(TIMEOUT, RESUME)
    _feed(guard, 0.0, 5.0)
    assert guard.tick(8.0)
    # Back, but not for long enough yet:
    assert _feed(guard, 10.0, 11.5)
    # Steady for the resume time:
    assert not _feed(guard, 11.5, 13.0)


def test_a_flapping_input_does_not_resume_between_gaps():
    guard = InputGuard(TIMEOUT, RESUME)
    _feed(guard, 0.0, 2.0)
    assert guard.tick(4.0)  # lost
    for start in (10.0, 13.0, 16.0):  # 1 s bursts separated by gaps beyond the timeout
        assert _feed(guard, start, start + 1.0)
        assert guard.tick(start + 2.5)


def test_rest_is_the_urdf_config_start_pose_or_zero_where_there_is_none():
    config = {'shoulder_lift_initial_position': 1.72, 'elbow_flex_initial_position': -1.55}
    joints = [
        'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint',
        'wrist_yaw_joint', 'wrist_roll_joint', 'gripper_joint',
    ]
    rest = rest_positions(config, joints)
    assert rest['shoulder_lift_joint'] == 1.72
    assert rest['elbow_flex_joint'] == -1.55
    assert rest['shoulder_pan_joint'] == 0.0 and rest['wrist_roll_joint'] == 0.0
    assert rest['wrist_yaw_joint'] == 0.0
    assert 'gripper_joint' not in rest  # the gripper is left where the leader had it


REST = {'shoulder_lift_joint': 1.72}


def test_hold_repeats_the_captured_pose_and_never_moves_the_gripper():
    pose = fallback_pose(
        'hold', REST, {'shoulder_lift_joint': 0.5}, {'shoulder_lift_joint': 0.3}, 0.7
    )
    assert pose == {'shoulder_lift_joint': 0.3, 'gripper_joint': 0.7}


def test_hold_without_a_captured_pose_uses_the_measured_one():
    pose = fallback_pose('hold', REST, {'shoulder_lift_joint': 0.5}, {}, 0.1)
    assert pose['shoulder_lift_joint'] == 0.5


def test_rest_goes_to_the_rest_pose_with_the_gripper_where_it_is():
    pose = fallback_pose('rest', REST, {'shoulder_lift_joint': 0.5}, {}, 0.4)
    assert pose == {'shoulder_lift_joint': 1.72, 'gripper_joint': 0.4}


def test_fallback_does_not_invent_a_gripper_position():
    assert fallback_pose('rest', REST, {}, {}, None) == REST


def test_teleop_status_levels():
    assert guard_summary(False, 'ext', False, False, 'hold')[0] == 0
    assert guard_summary(True, 'ext', False, False, 'hold')[0] == 0
    assert guard_summary(True, 'ext', True, False, 'hold')[0] == 1
    assert guard_summary(True, 'leader', False, True, 'rest')[0] == 2


def _params():
    config = yaml.safe_load((ROOT / 'config' / 'leader_watchdog.yaml').read_text(encoding='utf-8'))
    return config['/**/leader_watchdog_node']['ros__parameters']


def test_config_file_sets_exactly_the_declared_parameters():
    params = _params()
    node = (ROOT / 'so_arm_bringup' / 'leader_watchdog_node.py').read_text(encoding='utf-8')
    # joint_names has no default: follower.launch.py passes the bridge's joints.
    assert set(params) == set(re.findall(r"declare_parameter\('(\w+)'", node)) - {'joint_names'}
    assert params['timeout'] > 0 and params['resume_after'] > 0 and params['rate'] > 0
    assert params['timeout'] > 1 / params['rate']  # the check must run more often than the timeout


def test_config_declares_only_valid_on_stale_choices():
    assert _params()['ext_on_stale'] in ('hold', 'rest', 'none')


def test_the_watchdog_never_calls_the_emergency_stop():
    node = (ROOT / 'so_arm_bringup' / 'leader_watchdog_node.py').read_text(encoding='utf-8')
    assert 'create_client' not in node and 'SetBool' not in node


def test_follower_launch_loads_the_config_file():
    launch = (ROOT / 'launch' / 'follower.launch.py').read_text(encoding='utf-8')
    assert "'leader_watchdog.yaml'" in launch


# follower.launch.py passes the bridge's joints; the node has no default for them.
JOINT_NAMES = Parameter('joint_names', Parameter.Type.STRING_ARRAY, [
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint', 'wrist_flex_joint',
    'wrist_roll_joint', 'gripper_joint',
])


def test_watchdog_uses_configured_six_dof_joints():
    node = LeaderWatchdogNode(parameter_overrides=[
        Parameter('joint_names', Parameter.Type.STRING_ARRAY, [
            'shoulder_pan_joint', 'wrist_yaw_joint', 'wrist_roll_joint', 'gripper_joint',
        ]),
    ])
    try:
        assert node._rest == {
            'shoulder_pan_joint': 0.0, 'wrist_yaw_joint': 0.0, 'wrist_roll_joint': 0.0,
        }
    finally:
        node.destroy_node()


@pytest.fixture
def node():
    """Return a node with no leader arm, tracking your own node, and mocked publishers."""
    node = LeaderWatchdogNode(parameter_overrides=[JOINT_NAMES])
    node._selected = False
    node._teleop = True
    node._status_pub = Mock()
    node._fallback_pub = Mock()
    node._rest_pub = Mock()
    yield node
    node.destroy_node()


def _tick(node, now, *, message=False):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=now):
        if message:
            node._ext.on_message(now)
        node._on_timer()


def _status(node):
    node._publish_status(False)
    status = node._status_pub.publish.call_args.args[0].status[0]
    return status, {item.key: item.value for item in status.values}


def _published_pose(node):
    message = node._rest_pub.publish.call_args.args[0]
    assert len(message.name) == len(message.position)
    return dict(zip(message.name, message.position))


def test_diagnostic_names_the_node_and_the_arm(node):
    status, values = _status(node)
    assert status.name == 'leader_watchdog_node: teleop'
    assert status.hardware_id == node.get_parameter('hardware_id').value
    assert status.level == DiagnosticStatus.OK
    assert values['source'] == 'ext' and values['stale'] == 'false'


def test_silent_own_node_is_held_at_the_measured_pose_and_resumes(node):
    node._ext_mode = 'hold'
    node._on_measured(
        JointState(name=['shoulder_pan_joint', 'gripper_joint'], position=[0.2, 0.5])
    )
    _tick(node, 0.0, message=True)
    _tick(node, 1.1)
    assert node._ext_stale
    node._fallback_pub.publish.assert_called_with(Bool(data=True))
    assert _published_pose(node) == {'shoulder_pan_joint': 0.2, 'gripper_joint': 0.5}
    status, values = _status(node)
    assert status.level == DiagnosticStatus.WARN
    assert values['stale'] == 'true' and values['on_stale'] == 'hold'
    for now in (2.0, 2.9, 3.8, 4.1):  # back, steady for the resume time
        _tick(node, now, message=True)
    assert not node._ext_stale
    node._fallback_pub.publish.assert_called_with(Bool(data=False))


def test_silent_own_node_goes_to_rest_by_default(node):
    assert node._ext_mode == 'rest'
    node._on_measured(JointState(name=['gripper_joint'], position=[0.5]))
    _tick(node, 0.0, message=True)
    _tick(node, 1.1)
    assert node._ext_stale
    pose = _published_pose(node)
    assert pose['gripper_joint'] == 0.5  # the gripper stays where it is
    assert pose['shoulder_lift_joint'] == node._rest['shoulder_lift_joint']  # the rest pose


def test_own_node_that_never_publishes_goes_to_rest(node):
    node._ext = InputGuard(1.0, 2.0, start=0.0)
    _tick(node, 0.5)
    assert not node._ext_stale  # given the timeout to show up
    _tick(node, 1.5)
    assert node._ext_stale
    node._fallback_pub.publish.assert_called_with(Bool(data=True))
    assert _published_pose(node)['shoulder_lift_joint'] == node._rest['shoulder_lift_joint']


def test_on_stale_none_never_falls_back(node):
    node._ext_mode = 'none'
    _tick(node, 0.0, message=True)
    _tick(node, 5.0)
    assert not node._ext_stale


def test_own_node_is_not_guarded_while_moveit_is_in_control(node):
    node._teleop = False
    _tick(node, 0.0, message=True)
    _tick(node, 5.0)
    assert not node._ext_stale
    assert _status(node)[0].message == 'MoveIt is in control'


def test_emergency_stop_is_only_reported(node):
    node._on_estop(Bool(data=True))
    status, values = _status(node)
    assert status.level == DiagnosticStatus.ERROR
    assert values['emergency_stop'] == 'true'


def test_published_rest_without_gripper_feedback_has_no_gripper_target(node):
    _tick(node, 0.0)
    assert 'gripper_joint' not in _published_pose(node)


def test_watchdog_timer_works_when_simulated_clock_is_paused():
    node = LeaderWatchdogNode(parameter_overrides=[
        JOINT_NAMES,
        Parameter('use_sim_time', Parameter.Type.BOOL, True),
    ])
    node._selected = False
    node._teleop = True
    node._ext.on_message(time.monotonic() - 2.0)
    try:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not node._ext_stale:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert node._ext_stale
    finally:
        node.destroy_node()


@pytest.mark.parametrize('bad', [
    JointState(name=['shoulder_pan_joint'], position=[float('nan')]),
    JointState(name=['shoulder_pan_joint', 'shoulder_pan_joint'], position=[0.1, 0.2]),
    JointState(name=['shoulder_pan_joint'], position=[]),
])
def test_invalid_external_commands_do_not_prevent_staleness(node, bad):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=0.0):
        node._on_ext(JointState(name=['shoulder_pan_joint'], position=[0.1]))
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=1.1):
        node._on_ext(bad)
        assert node._ext.tick(1.1)


def test_invalid_feedback_does_not_replace_measured_pose(node):
    node._on_measured(JointState(name=['gripper_joint'], position=[0.2]))
    node._on_measured(JointState(name=['gripper_joint'], position=[float('nan')]))
    assert node._measured['gripper_joint'] == 0.2


def test_invalid_leader_message_does_not_refresh_the_guard(node):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=0.0):
        node._on_leader(JointState(name=['gripper_joint'], position=[0.1]))
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=1.1):
        node._on_leader(JointState(name=['gripper_joint'], position=[float('nan')]))
        assert node._leader.tick(1.1)
    assert node._gripper == 0.1


def test_a_missing_leader_sends_the_follower_to_rest_once_teleop_is_on():
    node = LeaderWatchdogNode(parameter_overrides=[JOINT_NAMES])
    node._rest_pub, node._fallback_pub, node._status_pub = Mock(), Mock(), Mock()
    try:
        node._leader = InputGuard(1.0, 2.0, start=0.0)  # never published
        node._on_selected(Bool(data=True))
        node._on_teleop(Bool(data=True))  # moveit_active: the missing leader does not matter
        _tick(node, 5.0)
        assert not node._fallback_published
        node._on_teleop(Bool(data=False))  # moveit_active false: teleop on, no leader, so rest
        _tick(node, 5.1)
        assert node._fallback_published
        assert 'shoulder_lift_joint' in _published_pose(node)
    finally:
        node.destroy_node()


def test_leader_is_lost_only_while_it_is_tracked_and_selected():
    node = LeaderWatchdogNode(parameter_overrides=[JOINT_NAMES])
    node._rest_pub, node._fallback_pub, node._status_pub = Mock(), Mock(), Mock()
    try:
        node._on_leader(JointState(name=['gripper_joint'], position=[0.1]))
        node._on_teleop(Bool(data=False))
        node._on_selected(Bool(data=False))  # leader not selected: silence does not matter
        # (your own node is the source then, and it is publishing)
        _tick(node, time.monotonic() + 5.0, message=True)
        assert not node._fallback_published
        node._on_selected(Bool(data=True))
        _tick(node, time.monotonic() + 5.0)
        assert node._fallback_published
        assert _published_pose(node)['gripper_joint'] == 0.1  # the gripper is left alone
    finally:
        node.destroy_node()
