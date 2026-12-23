"""Replay: reading an episode stream, interpolation, the run state machine and the node's wiring."""

import itertools
import json

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState
from so_arm_bringup.record_replay_node import RecordReplayNode
from so_arm_bringup.replay import interpolate, read_positions, ReplayRun
from so_arm_interfaces.srv import ReplayEpisode, StartEpisode, StartSession
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

JOINTS = ['shoulder_pan_joint', 'gripper_joint']


def test_interpolate_is_linear_and_holds_the_ends():
    times, rows = [0.0, 1.0, 3.0], [[0.0, 10.0], [1.0, 20.0], [3.0, 0.0]]
    assert interpolate(times, rows, -1) == [0.0, 10.0]
    assert interpolate(times, rows, 0.5) == pytest.approx([0.5, 15.0])
    assert interpolate(times, rows, 2.0) == pytest.approx([2.0, 10.0])
    assert interpolate(times, rows, 9) == [3.0, 0.0]


def _run(**kw):
    return ReplayRun([0.0, 1.0], [[0.0, 0.0], [1.0, 0.5]], **kw)


def test_run_waits_at_the_first_sample_until_the_arm_is_there_then_plays():
    run = _run()
    assert run.tick(0.0, [0.5, 0.0], True) == ([0.0, 0.0], 'preparing')  # too far away
    assert run.tick(1.0, [0.01, 0.0], False) == ([0.0, 0.0], 'preparing')  # not following yet
    command, status = run.tick(2.0, [0.01, 0.0], True)  # clock starts here
    assert status == 'playing' and command == [0.0, 0.0]
    assert run.tick(2.5, [0.3, 0.1], True)[0] == pytest.approx([0.5, 0.25])
    assert run.tick(3.2, [1.0, 0.5], True)[0] == [1.0, 0.5]  # holding the last sample
    assert run.tick(3.4, [1.0, 0.5], True) == (None, 'finished')


def test_run_fails_when_the_arm_never_arrives_or_the_source_is_lost():
    run = _run(max_prepare_s=2.0)
    run.tick(0.0, [0.5, 0.0], True)
    assert run.tick(3.0, [0.5, 0.0], True)[1].startswith('failed')
    run = _run()
    run.tick(0.0, [0.0, 0.0], True)
    command, status = run.tick(0.5, [0.0, 0.0], False)
    assert command is None and status.startswith('failed') and 'stopped following' in run.reason
    assert run.tick(1.0, [0.0, 0.0], True) == (None, 'failed')  # stays failed


# ── the node ───────────────────────────────────────────────────────────────────

_counter = itertools.count()


@pytest.fixture
def node(tmp_path):
    if not rclpy.ok():
        rclpy.init()
    params = [
        Parameter('datasets_dir', value=str(tmp_path)),
        Parameter('joint_names', value=JOINTS),
        Parameter('leader.action_topic', value='/leader/joint_states'),
    ]
    node = RecordReplayNode(parameter_overrides=params)
    yield node
    node.destroy_node()


class _Client:
    srv_name = 'fake'

    def __init__(self, calls, name, ready=True):
        self.calls, self.name, self.ready = calls, name, ready

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append((self.name, request.data))

        class _Future:
            def add_done_callback(self, callback):
                class _Done:
                    @staticmethod
                    def result():
                        return type('R', (), {'success': True, 'message': ''})()

                callback(_Done)

        return _Future()


def _record(node, rows):
    """Record one episode: the state and action streams carry the rows at 0.1 s steps."""
    state = next(s for s in node._streams if s.role == 'state')
    action = next(s for s in node._streams if s.role == 'action')
    node._session_start_cb(StartSession.Request(dataset='demo'), StartSession.Response())
    node._episode_start_cb(StartEpisode.Request(task='t'), StartEpisode.Response())
    stamp = node.get_clock().now().nanoseconds
    for step, row in enumerate(rows):
        data = serialize_message(JointState(name=JOINTS, position=row))
        node._writer.write(action.topic, data, stamp + step * 100_000_000)
        node._writer.write(state.topic, data, stamp + step * 100_000_000)
    node._close_episode('success')


@pytest.fixture
def follower(node):
    """The node with fake moveit/use_leader services and the follower's status topics."""
    calls = []
    node._moveit_client = _Client(calls, 'moveit')
    node._use_leader_client = _Client(calls, 'use_leader')
    node._on_flag('moveit_active', False)
    node._on_flag('use_leader_active', True)
    node._on_flag('emergency_stop_active', False)
    node._yields = []
    node._yield_pub = type('P', (), {'publish': lambda self, m: node._yields.append(m.data)})()
    return calls


def _replay(node, episode=-1, dataset='demo'):
    return node._replay_start_cb(
        ReplayEpisode.Request(dataset=dataset, episode=episode), ReplayEpisode.Response()
    )


def test_read_positions_follows_the_recorded_timing(node, tmp_path):
    _record(node, [[0.0, 0.0], [0.5, 0.1], [1.0, 0.2]])
    manifest = json.loads((tmp_path / 'demo' / 'episode_000000' / 'episode.json').read_text())
    times, rows = read_positions(
        str(tmp_path / 'demo' / 'episode_000000' / 'bag'), manifest['action_topic'], JOINTS
    )
    assert times == pytest.approx([0.0, 0.1, 0.2]) and rows[1] == [0.5, 0.1]


def test_replay_is_refused_until_the_follower_stack_is_up(node):
    _record(node, [[0.0, 0.0], [1.0, 0.0]])
    response = _replay(node)
    assert not response.success and 'follower stack is not up' in response.message


def test_replay_refusals(node, follower):
    assert not _replay(node, dataset='nothing').success
    _record(node, [[0.0, 0.0], [1.0, 0.0]])
    assert not _replay(node, episode=7).success
    assert not _replay(node, dataset='../x').success
    node._on_flag('emergency_stop_active', True)
    assert 'emergency' in _replay(node).message
    node._seen['emergency_stop_active'] = False
    node._session_start_cb(StartSession.Request(dataset='demo'), StartSession.Response())
    node._episode_start_cb(StartEpisode.Request(task='t'), StartEpisode.Response())
    assert 'recorded' in _replay(node).message


def test_replay_switches_to_ext_plays_and_gives_the_source_back(node, follower):
    _record(node, [[0.0, 0.0], [1.0, 0.0]])
    assert _replay(node).success
    assert follower == [] and node._yields == [True]  # the first sample is published first
    node._switch_at = 0.0
    node._on_replay_tick()
    assert follower == [('use_leader', False)] and node._switched
    assert not _replay(node).success  # one at a time
    published = []
    node._replay_pub = type('P', (), {'publish': lambda self, m: published.append(list(m.position))})()
    node._seen['active_joint_input'] = 'ext'
    node._measured = dict(zip(JOINTS, [0.0, 0.0]))
    for _ in range(3):  # reaches the start, starts the clock
        node._on_replay_tick()
    assert published[0] == [0.0, 0.0]
    node._run._play_start -= 10  # jump past the end and the hold
    node._on_replay_tick()
    assert node._run is None
    assert follower[-1] == ('use_leader', True)
    assert node._yields == [True, False]


def test_replay_stop_and_estop_end_the_replay_and_restore_the_source(node, follower):
    _record(node, [[0.0, 0.0], [1.0, 0.0]])
    assert not node._replay_stop_cb(Trigger.Request(), Trigger.Response()).success
    assert _replay(node).success
    assert node._replay_stop_cb(Trigger.Request(), Trigger.Response()).success
    assert node._run is None and follower == []  # stopped in the pre-roll: nothing to restore
    assert _replay(node).success
    node._switch_at = 0.0
    node._on_replay_tick()
    assert node._replay_stop_cb(Trigger.Request(), Trigger.Response()).success
    assert follower[-1] == ('use_leader', True)
    assert _replay(node).success
    node._on_flag('emergency_stop_active', True)
    assert node._run is None and node._yields[-1] is False


# ── the SetBool buttons ────────────────────────────────────────────────────────

from std_srvs.srv import SetBool  # noqa: E402


def _press(node, callback, value=True):
    reply = callback(SetBool.Request(data=value))
    return reply


def _set(node, **values):
    result = node.set_parameters([Parameter(k, value=v) for k, v in values.items()])
    return all(r.successful for r in result)


def test_parameters_are_validated(node):
    assert not _set(node, dataset='../escape')
    assert not _set(node, replay_episode=-2)
    assert _set(node, dataset='demo', task='pick', replay_episode=3)


def test_session_episode_and_the_three_ends_work_as_buttons(node, tmp_path):
    assert _press(node, node._session_switch)[0] is False  # no dataset set
    _set(node, dataset='demo', task='pick the cube')
    assert _press(node, node._session_switch)[0]
    assert _press(node, node._episode_switch)[0]
    assert node._state.in_episode
    assert _press(node, node._episode_switch, False)[0]  # false = accept
    manifest = json.loads((tmp_path / 'demo' / 'episode_000000' / 'episode.json').read_text())
    assert manifest['outcome'] == 'success' and manifest['task'] == 'pick the cube'

    for outcome, who in (('failure', 'fail'), ('discarded', 'discard')):
        assert _press(node, node._episode_switch)[0]
        ok, message = node._finish_episode(SetBool.Request(data=False), outcome)
        assert not ok and 'send true' in message and node._state.in_episode  # false is no press
        assert node._finish_episode(SetBool.Request(data=True), outcome)[0], who
    manifest = json.loads((tmp_path / 'demo' / 'episode_000001' / 'episode.json').read_text())
    assert manifest['outcome'] == 'failure'
    assert not (tmp_path / 'demo' / 'episode_000002').exists()  # the discarded one moved aside
    assert _press(node, node._session_switch, False)[0]
    assert not _press(node, node._episode_switch, False)[0]  # nothing open


def test_replay_button_uses_the_dataset_and_episode_parameters(node, follower):
    _record(node, [[0.0, 0.0], [1.0, 0.0]])
    _set(node, dataset='demo', replay_episode=5)
    assert 'no episode 5' in _press(node, node._replay_switch)[1]
    _set(node, replay_episode=0)
    assert _press(node, node._replay_switch)[0] and node._replay_index == 0
    assert _press(node, node._replay_switch, False)[0] and node._run is None
