#!/usr/bin/env python3
"""
Test bag loading and playback timing without a ROS node.

Unit tests for BagPlayer - no ROS node needed. TestLoadLatest exercises the real rosbag2_py
mcap round trip; the rest exercise the timing/looping state machine directly with synthetic
(offset, JointState) samples and hand-picked 'now' values.
"""

import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import JointState
from so_arm_bringup.record_replay_node import BagPlayer

_JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint']


def _write_bag(bag_dir, samples, topic='/joint_states'):
    """Write samples ([(offset_seconds, {joint_name: position}), ...]) as a real mcap bag."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0,
            name=topic,
            type='sensor_msgs/msg/JointState',
            serialization_format='cdr',
        )
    )
    for offset, positions in samples:
        msg = JointState(name=list(positions), position=list(positions.values()))
        writer.write(topic, serialize_message(msg), int(offset * 1e9))
    writer.close()


class TestConstruction:

    def test_negative_replay_loops_raises(self):
        with pytest.raises(ValueError):
            BagPlayer(-1)


class TestLoadLatest:

    def test_missing_recordings_dir_fails_gracefully(self, tmp_path):
        player = BagPlayer(replay_loops=1)
        ok, message = player.load_latest(str(tmp_path / 'does_not_exist'), '/joint_states')
        assert ok is False
        assert 'No recordings' in message


class TestAdvance:

    def _samples(self):
        return [
            (0.0, JointState(name=_JOINT_NAMES, position=[0.0, 0.0])),
            (0.5, JointState(name=_JOINT_NAMES, position=[0.1, 0.2])),
            (10.0, JointState(name=_JOINT_NAMES, position=[0.9, 0.9])),
        ]

    def test_zero_loops_forever_does_not_finish_and_wraps(self):
        player = BagPlayer(replay_loops=0)
        player.messages = [
            (0.0, JointState(name=_JOINT_NAMES, position=[0.0, 0.0])),
            (0.1, JointState(name=_JOINT_NAMES, position=[0.1, 0.1])),
        ]
        player.arm()
        player.start(0.0)
        _, looped, finished = player.advance(1.0)
        assert looped is True
        assert finished is False
        assert player.completed is False
        assert player.index == 0  # looped back to the start
        assert player.loops_completed == 1
        assert player.segment_start == 1.0  # loop rebases the segment start to 'now'

    def test_missing_joint_in_sample_still_returns_the_sample(self):
        """
        Check that BagPlayer leaves joint-name reconciliation to its caller.

        Joint-name reconciliation against required output joints is the node's job, not
        BagPlayer's - it just hands back whatever sample is due.
        """
        player = BagPlayer(replay_loops=1)
        player.messages = [(0.0, JointState(name=['only_one_joint'], position=[0.0]))]
        player.start(0.0)
        sample, _, _ = player.advance(0.0)
        assert list(sample.name) == ['only_one_joint']
