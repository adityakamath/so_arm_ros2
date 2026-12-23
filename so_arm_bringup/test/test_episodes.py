"""Sessions and episodes without ROS: dataset folders, indices, manifests, stream tables."""

import json

import pytest
from so_arm_bringup import episodes


def _store(tmp_path, name='demo', fps=30):
    return episodes.DatasetStore(str(tmp_path), name, fps, {'robot': {'model': 'so101'}})


def test_dataset_names_cannot_escape_the_datasets_folder():
    assert episodes.check_dataset_name('pick_cube-1.0') is None
    for bad in ('', '..', '../x', 'a/b', 'a\\b', '.hidden', 'a..b'):
        assert episodes.check_dataset_name(bad)


def test_open_creates_dataset_json_and_refuses_another_fps(tmp_path):
    assert _store(tmp_path).open() is None
    meta = json.loads((tmp_path / 'demo' / 'dataset.json').read_text())
    assert meta['fps'] == 30 and meta['robot'] == {'model': 'so101'}
    assert _store(tmp_path).open() is None  # opening again is fine
    assert '30 fps' in _store(tmp_path, fps=60).open()


def test_indices_are_consecutive_and_a_discarded_index_is_reused(tmp_path):
    store = _store(tmp_path)
    store.open()
    assert store.next_index() == 0
    for index in range(3):
        store.write_manifest(index, {'episode_index': index})
    assert store.indices() == [0, 1, 2] and store.next_index() == 3
    moved = store.discard(2)
    assert '.discarded-' in moved and store.indices() == [0, 1]
    assert store.next_index() == 2
    assert store.discard(9) is None


def test_manifest_round_trips(tmp_path):
    store = _store(tmp_path)
    store.open()
    store.write_manifest(0, {'episode_index': 0, 'task': 'pick'})
    assert store.read_manifest(0)['task'] == 'pick'


def test_streams_follow_the_profile_and_refuse_duplicates():
    streams = episodes.build_streams(
        'joint_states',
        '/leader/joint_states',
        ['joint_commands', 'x:std_msgs/msg/String'],
        ['cam=cam/compressed'],
        ['cam=cam/camera_info'],
        ['moveit_active'],
    )
    roles = {s.topic: s.role for s in streams}
    assert roles == {
        'joint_states': 'state',
        '/leader/joint_states': 'action',
        'joint_commands': 'aux',
        'x': 'aux',
        'cam/compressed': 'image',
        'cam/camera_info': 'camera_info',
        'moveit_active': 'status',
    }
    assert [s.type for s in streams if s.topic == 'x'] == ['std_msgs/msg/String']
    assert [s.type for s in streams if s.role == 'image'] == ['sensor_msgs/msg/CompressedImage']
    assert all(s.latched for s in streams if s.role == 'status')
    with pytest.raises(ValueError):
        episodes.build_streams('a', 'a', [], [], [], [])


def test_no_action_topic_means_next_state():
    streams = episodes.build_streams('joint_states', '', [], [], [], [])
    manifest = episodes.build_manifest(0, 't', 30, 'moveit', ['j'], streams, {}, 0.0)
    assert manifest['action'] == 'next_state' and manifest['action_topic'] is None
    streams = episodes.build_streams('joint_states', 'a', [], [], [], [])
    manifest = episodes.build_manifest(0, 't', 30, 'leader', ['j'], streams, {}, 0.0)
    assert manifest['action'] == 'topic' and manifest['action_topic'] == 'a'
    assert manifest['outcome'] is None and manifest['fps'] == 30


def test_state_machine_orders_session_and_episode_calls(tmp_path):
    state = episodes.RecorderState()
    assert not state.start_episode('t', 0.0)[0]  # no session
    assert not state.end_episode('success')[0]
    assert not state.stop_session()[0]
    assert state.start_session(_store(tmp_path))[0]
    assert not state.start_session(_store(tmp_path, 'other'))[0]
    assert not state.end_episode('success')[0]  # no episode
    assert state.start_episode('t', 1.0) == (True, 'episode 0 open')
    assert not state.start_episode('t', 2.0)[0]  # one at a time
    assert not state.stop_session()[0]  # episode still open
    assert not state.end_episode('great')[0]  # refused, still open
    assert state.in_episode
    assert state.end_episode('')[0] and not state.in_episode  # default: success
    assert state.stop_session()[0] and not state.in_session


def test_a_discarded_episode_gives_its_index_back(tmp_path):
    state = episodes.RecorderState()
    state.start_session(_store(tmp_path))
    state.start_episode('t', 0.0)
    state.store.write_manifest(state.index, {})
    state.end_episode('discarded')
    state.store.discard(0)
    assert state.start_episode('t', 1.0) == (True, 'episode 0 open')


def test_topic_lists_split_on_commas():
    assert episodes.split_topics('') == []
    assert episodes.split_topics(' a , b:std_msgs/msg/String ,,') == ['a', 'b:std_msgs/msg/String']


def test_two_discards_in_the_same_second_do_not_collide(tmp_path):
    store = _store(tmp_path)
    store.open()
    moved = []
    for _ in range(2):
        store.write_manifest(0, {})
        moved.append(store.discard(0))
    assert moved[0] != moved[1]


def test_cameras_are_named_and_paired_with_their_camera_info():
    streams = episodes.build_streams(
        'joint_states',
        'a',
        [],
        ['wrist=image_raw/compressed', 'top=/top/image/compressed'],
        ['wrist=camera_info'],
        [],
    )
    manifest = episodes.build_manifest(0, 't', 30, 'leader', ['j'], streams, {}, 0.0)
    assert manifest['cameras'] == {
        'wrist': {'image_topic': 'image_raw/compressed', 'camera_info_topic': 'camera_info'},
        'top': {'image_topic': '/top/image/compressed', 'camera_info_topic': None},
    }


def test_cameras_without_a_name_or_with_a_repeated_name_are_refused():
    for images in (['image_raw/compressed'], ['a=x', 'a=y']):
        with pytest.raises(ValueError):
            episodes.build_streams('s', 'a', [], images, [], [])
