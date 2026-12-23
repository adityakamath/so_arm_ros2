"""record_replay_node: sessions and episodes end to end, with real mcap files."""

import itertools
import json
import os

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import JointState
from so_arm_bringup.record_replay_node import EpisodeWriter, RecordReplayNode
from so_arm_interfaces.srv import EndEpisode, StartEpisode, StartSession
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

_counter = itertools.count()
JOINTS = ['shoulder_pan_joint', 'gripper_joint']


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


def _state_msg(position):
    return serialize_message(JointState(name=JOINTS, position=[position, 0.0]))


def _read(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    rows = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        rows.append((topic, data, stamp))
    return rows


def _start_session(node, name='demo'):
    return node._session_start_cb(StartSession.Request(dataset=name), StartSession.Response())


def _start_episode(node, task='pick the cube'):
    return node._episode_start_cb(StartEpisode.Request(task=task), StartEpisode.Response())


def _end_episode(node, outcome=''):
    return node._episode_end_cb(EndEpisode.Request(outcome=outcome), EndEpisode.Response())


def _stream(node, role):
    return next(s for s in node._streams if s.role == role)


def test_calls_out_of_order_are_refused(node):
    assert not _start_episode(node).success
    assert not _end_episode(node).success
    assert not node._session_stop_cb(Trigger.Request(), Trigger.Response()).success
    assert not _start_session(node, '../escape').success


def test_two_episodes_are_two_mcap_files_with_manifests(node, tmp_path):
    assert _start_session(node).success
    state, action = _stream(node, 'state'), _stream(node, 'action')
    for episode in range(2):
        response = _start_episode(node, f'task {episode}')
        assert response.success and response.episode_index == episode
        for step in range(5):
            node._on_raw(state, _state_msg(0.1 * step))
            node._on_raw(action, _state_msg(0.2 * step))
        assert _end_episode(node, 'success').success
        # between episodes nothing is recorded
        node._on_raw(state, _state_msg(9.0))
    for episode in range(2):
        folder = tmp_path / 'demo' / f'episode_{episode:06d}'
        manifest = json.loads((folder / 'episode.json').read_text())
        assert manifest['task'] == f'task {episode}' and manifest['outcome'] == 'success'
        assert manifest['fps'] == 30 and manifest['action_topic'] == '/leader/joint_states'
        assert manifest['message_counts'] == {'/joint_states': 5, '/leader/joint_states': 5}
        rows = _read(str(folder / 'bag'))
        assert sorted({t for t, _, _ in rows}) == ['/joint_states', '/leader/joint_states']
        positions = [
            deserialize_message(d, JointState).position[0] for t, d, _ in rows if t == '/joint_states'
        ]
        assert positions == pytest.approx([0.0, 0.1, 0.2, 0.3, 0.4])
    assert node._state.store.indices() == [0, 1]


def test_discarding_gives_the_index_back_and_keeps_the_files_aside(node, tmp_path):
    _start_session(node)
    _start_episode(node)
    node._on_raw(_stream(node, 'state'), _state_msg(0.0))
    assert _end_episode(node, 'discarded').success
    assert [p.name for p in (tmp_path / 'demo').iterdir() if 'discarded' in p.name]
    assert _start_episode(node).episode_index == 0


def test_stopping_the_session_discards_an_open_episode(node, tmp_path):
    _start_session(node)
    _start_episode(node)
    assert node._session_stop_cb(Trigger.Request(), Trigger.Response()).success
    assert not node._state.in_session and not node._state.in_episode
    assert node._state.store is None
    assert not (tmp_path / 'demo' / 'episode_000000').exists()


def test_status_topics_are_written_at_the_start_of_each_episode(node, tmp_path):
    _start_session(node)
    status = _stream(node, 'status')
    node._on_raw(status, serialize_message(Bool(data=True)))  # latched, before any episode
    _start_episode(node)
    node._on_raw(_stream(node, 'state'), _state_msg(0.0))
    _end_episode(node)
    rows = _read(str(tmp_path / 'demo' / 'episode_000000' / 'bag'))
    first = [(t, deserialize_message(d, Bool).data) for t, d, _ in rows if t == status.topic]
    assert first == [(status.topic, True)]


def test_a_session_resumes_after_the_existing_episodes(node, tmp_path):
    _start_session(node)
    _start_episode(node)
    _end_episode(node)
    node._session_stop_cb(Trigger.Request(), Trigger.Response())
    assert _start_session(node).success
    assert _start_episode(node).episode_index == 1


def test_episode_time_ends_the_episode(node):
    node._episode_time = 0.0
    _start_session(node)
    _start_episode(node)
    node._episode_time = 0.001
    node._wall_start -= 5
    node._on_timer()
    assert not node._state.in_episode


def test_writer_reports_a_bad_location(tmp_path):
    blocked = tmp_path / 'file'
    blocked.write_text('x')
    writer = EpisodeWriter(os.path.join(str(blocked), 'bag'), [('/a', 'std_msgs/msg/Bool')])
    assert writer.open() and not writer.is_open


def test_a_stream_without_messages_is_named_in_the_manifest(node, tmp_path):
    _start_session(node)
    _start_episode(node)
    node._on_raw(_stream(node, 'state'), _state_msg(0.0))
    _end_episode(node)
    manifest = json.loads((tmp_path / 'demo' / 'episode_000000' / 'episode.json').read_text())
    assert manifest['empty_streams'] == ['/leader/joint_states', '/joint_commands']
