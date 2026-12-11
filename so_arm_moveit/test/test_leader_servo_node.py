#!/usr/bin/env python3
"""Unit tests for leader_servo_node's jog law - pure function, no ROS graph."""

import pytest

from so_arm_moveit.leader_servo_node import jog_velocities

_JOINTS = ['a', 'b', 'c']


def _jog(leader, follower, gain=3.0, max_velocity=1.5, deadband=0.005):
    return jog_velocities(leader, follower, _JOINTS, gain, max_velocity, deadband)


def test_proportional_to_error():
    assert _jog({'a': 0.1, 'b': -0.2, 'c': 0.0}, {'a': 0.0, 'b': 0.0, 'c': 0.0}) == \
        pytest.approx([0.3, -0.6, 0.0])


def test_capped_at_max_velocity_both_ways():
    assert _jog({'a': 2.0, 'b': -2.0, 'c': 0.0}, {'a': 0.0, 'b': 0.0, 'c': 0.0}) == \
        pytest.approx([1.5, -1.5, 0.0])


def test_zero_inside_deadband():
    assert _jog({'a': 0.004, 'b': -0.004, 'c': 0.006}, {'a': 0.0, 'b': 0.0, 'c': 0.0}) == \
        pytest.approx([0.0, 0.0, 0.018])


def test_one_velocity_per_joint_in_joint_order():
    leader = {'c': 0.1, 'a': 0.2, 'b': 0.3, 'extra': 9.0}
    follower = {'a': 0.0, 'b': 0.0, 'c': 0.0}
    assert _jog(leader, follower) == pytest.approx([0.6, 0.9, 0.3])
