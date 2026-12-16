"""The leader watchdog: when the follower is sent back to rest, and when it follows again."""

from pathlib import Path
import re
import time
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.task import Future
from sensor_msgs.msg import JointState
from so_arm_bringup.leader_watchdog_node import (
    fallback_pose,
    guard_summary,
    LeaderWatchdog,
    LeaderWatchdogNode,
    rest_positions,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
import yaml

TIMEOUT, RESUME = 1.0, 2.0


def _feed(watchdog, start, stop, rate=0.1):
    """Deliver messages every `rate` s over [start, stop); return the last tick's answer."""
    t, lost = start, watchdog.lost
    while t < stop:
        watchdog.on_message(t)
        lost = watchdog.tick(t)
        t = round(t + rate, 6)
    return lost


def test_nothing_is_lost_before_the_first_message():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    assert not any(watchdog.tick(t) for t in (0.0, 5.0, 60.0))


def test_a_steady_leader_is_never_lost():
    assert not _feed(LeaderWatchdog(TIMEOUT, RESUME), 0.0, 30.0)


def test_silence_longer_than_the_timeout_loses_the_leader():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 5.0)
    assert not watchdog.tick(5.0 + 0.9)  # a brief gap is tolerated
    assert watchdog.tick(5.0 + 1.2)
    assert watchdog.tick(5.0 + 30.0)  # and it stays lost while silent


def test_the_leader_is_followed_again_only_after_it_publishes_steadily():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 5.0)
    assert watchdog.tick(8.0)
    # Back, but not for long enough yet:
    assert _feed(watchdog, 10.0, 11.5)
    # Steady for the resume time:
    assert not _feed(watchdog, 11.5, 13.0)


def test_a_flapping_leader_does_not_resume_between_gaps():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 2.0)
    assert watchdog.tick(4.0)  # lost
    for start in (10.0, 13.0, 16.0):  # 1 s bursts separated by gaps beyond the timeout
        assert _feed(watchdog, start, start + 1.0)
        assert watchdog.tick(start + 2.5)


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


def test_config_file_sets_exactly_the_declared_parameters():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'config' / 'leader_watchdog.yaml').read_text(encoding='utf-8'))
    params = config['/**/leader_watchdog_node']['ros__parameters']
    node = (root / 'so_arm_bringup' / 'leader_watchdog_node.py').read_text(encoding='utf-8')
    # joint_names defaults to the bridge config and is overridden for the 6-DOF launch.
    assert set(params) == set(re.findall(r"declare_parameter\('(\w+)'", node)) - {'joint_names'}
    assert params['timeout'] > 0 and params['resume_after'] > 0 and params['rate'] > 0
    assert params['timeout'] > 1 / params['rate']  # the check must run more often than the timeout


def test_follower_launch_loads_the_config_file():
    root = Path(__file__).resolve().parents[1]
    launch = (root / 'launch' / 'follower.launch.py').read_text(encoding='utf-8')
    assert "'leader_watchdog.yaml'" in launch


def test_node_publishes_lost_only_while_the_leader_is_tracked_and_selected():
    node = Path(__file__).resolve().parents[1] / 'so_arm_bringup' / 'leader_watchdog_node.py'
    source = node.read_text(encoding='utf-8')
    # The silence check runs always; "lost" is only published for the tracked leader.
    assert 'and self._tracking' in source and 'and self._selected' in source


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


def test_published_rest_without_gripper_feedback_has_no_gripper_target(estop_node):
    estop_node._rest_pub = Mock()
    _tick(estop_node, 0.0)
    message = estop_node._rest_pub.publish.call_args.args[0]
    assert 'gripper_joint' not in message.name
    assert len(message.name) == len(message.position)


def test_tracking_status_levels():
    assert guard_summary(False, 'ext', False, False, 'hold')[0] == 0
    assert guard_summary(True, 'ext', False, False, 'hold')[0] == 0
    assert guard_summary(True, 'ext', True, False, 'hold')[0] == 1
    assert guard_summary(True, 'leader', False, True, 'rest')[0] == 2


def test_config_declares_only_valid_on_stale_choices():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'config' / 'leader_watchdog.yaml').read_text(encoding='utf-8'))
    assert config['/**/leader_watchdog_node']['ros__parameters']['ext_on_stale'] in (
        'hold', 'rest', 'estop', 'none')


def test_default_estop_service_is_relative_to_the_follower_namespace():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'config' / 'leader_watchdog.yaml').read_text(encoding='utf-8'))
    params = config['/**/leader_watchdog_node']['ros__parameters']
    assert params['estop_service'] == 'emergency_stop'
    node = LeaderWatchdogNode()
    try:
        assert node.get_parameter('estop_service').value == 'emergency_stop'
    finally:
        node.destroy_node()


@pytest.fixture
def estop_node():
    node = LeaderWatchdogNode(parameter_overrides=[
        Parameter('ext_on_stale', Parameter.Type.STRING, 'estop'),
        Parameter('leader_enabled', Parameter.Type.BOOL, False),
    ])
    node._tracking = True
    node._ext_stale = True
    node._estop_client = Mock()
    node._status_pub = Mock()
    yield node
    node.destroy_node()


def _status(node):
    node._publish_status(False)
    status = node._status_pub.publish.call_args.args[0]
    return status, {item.key: item.value for item in status.values}


def test_unavailable_estop_service_is_reported_as_error(estop_node):
    estop_node._estop_client.service_is_ready.return_value = False
    estop_node._on_ext_stale_change(True)
    status, values = _status(estop_node)
    assert status.level == DiagnosticStatus.ERROR
    assert values['estop_request'] == 'failed'
    assert 'not available' in values['estop_error']
    estop_node._estop_client.call_async.assert_not_called()


@pytest.mark.parametrize('outcome', ['rejected', 'exception', 'cancelled', 'accepted'])
def test_estop_response_is_reported(estop_node, outcome):
    future = Future()
    estop_node._estop_client.service_is_ready.return_value = True
    estop_node._estop_client.call_async.return_value = future
    estop_node._on_ext_stale_change(True)
    assert _status(estop_node)[1]['estop_request'] == 'pending'
    assert estop_node._estop_client.call_async.call_args.args[0].data is True
    if outcome == 'exception':
        future.set_exception(RuntimeError('transport failure'))
    elif outcome == 'cancelled':
        future.cancel()
    else:
        future.set_result(SetBool.Response(success=outcome == 'accepted', message='server result'))
    status, values = _status(estop_node)
    if outcome == 'accepted':
        assert values['estop_request'] == 'accepted'
        assert values['estop_error'] == ''
    else:
        assert status.level == DiagnosticStatus.ERROR
        assert values['estop_request'] == 'failed'
        assert values['estop_error']


def test_bridge_adjustment_status_expires_instead_of_reporting_old_results(estop_node):
    msg = DiagnosticStatus(values=[
        KeyValue(key='limit_clamped', value='true'),
        KeyValue(key='collision_adjusted', value='false'),
        KeyValue(key='collision_rejected', value='false'),
    ])
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=10.0):
        estop_node._on_bridge_status(msg)
        assert _status(estop_node)[1]['limit_clamped'] == 'true'
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=11.1):
        assert _status(estop_node)[1]['limit_clamped'] == 'unknown'


def test_missing_estop_response_is_reported_without_retry(estop_node):
    future = Future()
    estop_node._estop_client.service_is_ready.return_value = True
    estop_node._estop_client.call_async.return_value = future
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=10.0):
        estop_node._on_ext_stale_change(True)
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=16.0):
        estop_node._on_timer()
        status, values = _status(estop_node)
    assert status.level == DiagnosticStatus.ERROR
    assert values['estop_request'] == 'failed'
    assert 'timed out' in values['estop_error']
    estop_node._estop_client.call_async.assert_called_once()
    future.set_result(SetBool.Response(success=True))
    assert _status(estop_node)[1]['estop_request'] == 'accepted'


def _tick(node, now, *, message=False):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=now):
        if message:
            node._ext.on_message(now)
        node._on_timer()


def test_unavailable_service_is_retried_only_while_source_remains_stale(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = False
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    assert _status(estop_node)[1]['estop_request'] == 'failed'
    future = Future()
    estop_node._estop_client.service_is_ready.return_value = True
    estop_node._estop_client.call_async.return_value = future
    _tick(estop_node, 2.2)
    estop_node._estop_client.call_async.assert_called_once()
    assert _status(estop_node)[1]['estop_request'] == 'pending'
    future.set_result(SetBool.Response(success=True))


def test_switching_tracking_does_not_repeat_estop_for_same_loss(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = True
    estop_node._estop_client.call_async.return_value = Future()
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    estop_node._on_tracking(Bool(data=False))
    _tick(estop_node, 1.2)
    estop_node._on_tracking(Bool(data=True))
    _tick(estop_node, 1.3)
    estop_node._estop_client.call_async.assert_called_once()


def test_manual_estop_then_release_does_not_reactivate_same_loss(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = False
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    estop_node._on_estop(Bool(data=True))
    estop_node._on_estop(Bool(data=False))
    estop_node._estop_client.service_is_ready.return_value = True
    _tick(estop_node, 2.2)
    estop_node._estop_client.call_async.assert_not_called()


def test_timed_out_inflight_request_is_not_duplicated_after_a_new_loss(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = True
    future = Future()
    estop_node._estop_client.call_async.return_value = future
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    for now in (2.0, 2.9, 3.8, 4.1):
        _tick(estop_node, now, message=True)
    _tick(estop_node, 6.2)
    assert _status(estop_node)[1]['estop_request'] == 'failed'
    estop_node._estop_client.call_async.assert_called_once()
    future.set_result(SetBool.Response(success=True))
    _tick(estop_node, 6.3)
    estop_node._estop_client.call_async.assert_called_once()


def test_watchdog_timer_works_when_simulated_clock_is_paused():
    node = LeaderWatchdogNode(parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True),
        Parameter('leader_enabled', Parameter.Type.BOOL, False),
        Parameter('ext_on_stale', Parameter.Type.STRING, 'estop'),
    ])
    node._tracking = True
    node._estop_client = Mock()
    node._estop_client.service_is_ready.return_value = False
    node._ext.on_message(time.monotonic() - 2.0)
    try:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not node._ext_stale:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert node._ext_stale
        assert node._estop_request == 'failed'
    finally:
        node.destroy_node()


@pytest.mark.parametrize('bad', [
    JointState(name=['shoulder_pan_joint'], position=[float('nan')]),
    JointState(name=['shoulder_pan_joint', 'shoulder_pan_joint'], position=[0.1, 0.2]),
    JointState(name=['shoulder_pan_joint'], position=[]),
])
def test_invalid_external_commands_do_not_prevent_staleness(estop_node, bad):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=0.0):
        estop_node._on_ext(JointState(name=['shoulder_pan_joint'], position=[0.1]))
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=1.1):
        estop_node._on_ext(bad)
        assert estop_node._ext.tick(1.1)


def test_invalid_feedback_does_not_replace_measured_pose(estop_node):
    estop_node._on_measured(JointState(name=['gripper_joint'], position=[0.2]))
    estop_node._on_measured(JointState(name=['gripper_joint'], position=[float('nan')]))
    assert estop_node._measured['gripper_joint'] == 0.2


def test_discovery_retry_stops_when_input_recovers(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = False
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    for now in (1.2, 2.0, 2.8):
        _tick(estop_node, now, message=True)
    estop_node._estop_client.service_is_ready.return_value = True
    _tick(estop_node, 3.3, message=True)
    assert not estop_node._ext_stale
    estop_node._estop_client.call_async.assert_not_called()


def test_rejected_request_is_not_retried_until_a_new_loss(estop_node):
    estop_node._ext_stale = False
    estop_node._estop_client.service_is_ready.return_value = True
    first, second = Future(), Future()
    estop_node._estop_client.call_async.side_effect = [first, second]
    _tick(estop_node, 0.0, message=True)
    _tick(estop_node, 1.1)
    first.set_result(SetBool.Response(success=False, message='rejected'))
    _tick(estop_node, 2.2)
    estop_node._estop_client.call_async.assert_called_once()
    for now in (2.3, 3.2, 4.1, 4.4):
        _tick(estop_node, now, message=True)
    assert not estop_node._ext_stale
    _tick(estop_node, 5.5)
    assert estop_node._estop_client.call_async.call_count == 2
    second.set_result(SetBool.Response(success=True))


def test_invalid_leader_message_does_not_refresh_watchdog(estop_node):
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=0.0):
        estop_node._on_leader(JointState(name=['gripper_joint'], position=[0.1]))
    with patch('so_arm_bringup.leader_watchdog_node.time.monotonic', return_value=1.1):
        estop_node._on_leader(JointState(name=['gripper_joint'], position=[float('nan')]))
        assert estop_node._watchdog.tick(1.1)
    assert estop_node._gripper == 0.1


def test_synchronous_estop_send_error_is_reported(estop_node):
    estop_node._estop_client.service_is_ready.return_value = True
    estop_node._estop_client.call_async.side_effect = RuntimeError('send failed')
    estop_node._on_ext_stale_change(True)
    status, values = _status(estop_node)
    assert status.level == DiagnosticStatus.ERROR
    assert 'send failed' in values['estop_error']


def test_invalid_bridge_status_does_not_keep_previous_results(estop_node):
    estop_node._on_bridge_status(DiagnosticStatus(values=[
        KeyValue(key='limit_clamped', value='true'),
        KeyValue(key='collision_adjusted', value='false'),
        KeyValue(key='collision_rejected', value='false'),
    ]))
    estop_node._on_bridge_status(DiagnosticStatus(values=[
        KeyValue(key='limit_clamped', value='true'),
    ]))
    assert _status(estop_node)[1]['limit_clamped'] == 'unknown'
