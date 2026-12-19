#!/usr/bin/env python3
"""
launch_testing integration test for teleop.launch.py.

Needs no hardware and no physical joystick: this launch file only starts teleop_ik_node (joy_teleop
and the target visualizer run inside follower.launch.py), so it never receives real stick input
during the test - and the node does not require the follower stack to be running (the other
launch tests cover them together).

Scope note: this only checks that the node comes up alone and that publishing to the teleop topics
doesn't crash the process.
"""

import time
import unittest

from geometry_msgs.msg import TwistStamped
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import assert_clean_exits, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Float64


@pytest.mark.launch_test
def generate_test_description():
    # record_replay_node moved to so_arm_bringup's own record_replay.launch.py - teleop.launch.py
    # no longer writes anywhere on disk, so there's no recordings_dir to isolate here anymore.
    teleop_launch = launch.substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('so_arm_bringup'),
            'launch',
            'teleop.launch.py',
        ]
    )
    teleop = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(teleop_launch),
    )
    return launch.LaunchDescription(
        [
            teleop,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


class TestTeleopNodesComeUp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_teleop_launch')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_the_ik_node_comes_up(self):
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and 'teleop_ik_node' not in self._node.get_node_names():
            rclpy.spin_once(self._node, timeout_sec=0.2)
        self.assertIn('teleop_ik_node', self._node.get_node_names())

    def test_no_joystick_switch_or_toggle_node_is_started(self):
        # Those belong to follower.launch.py; a second joint_state_switch_node would fight it,
        # and a second joy_teleop would call every toggle twice.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.2)
        names = set(self._node.get_node_names())
        started = {
            'joint_state_switch_node',
            'bool_toggle_node',
            'joy_teleop',
            'target_visualizer_node',
        }
        self.assertFalse(started & names, names)


class TestTeleopTopicsAcceptInput(unittest.TestCase):
    """Smoke only: no /robot_description here for teleop_ik_node, just proves no crash."""

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_teleop_launch')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_target_teleop_accepts_twist(self):
        pub = self._node.create_publisher(TwistStamped, '/target_teleop', 10)
        deadline = time.monotonic() + 10.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.2)
        msg = TwistStamped()
        msg.twist.linear.x = 0.1
        pub.publish(msg)
        rclpy.spin_once(self._node, timeout_sec=0.5)  # give the process a beat to choke if it will

    def test_gripper_teleop_accepts_float(self):
        pub = self._node.create_publisher(Float64, '/gripper_teleop', 10)
        deadline = time.monotonic() + 10.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.2)
        pub.publish(Float64(data=0.5))
        rclpy.spin_once(self._node, timeout_sec=0.5)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        # -2 (SIGINT): the test framework's own shutdown signal - so_arm_control's Python
        # nodes catch it and exit 0, but joy_teleop (not this package's code) exits with the
        # raw signal code, which is still a clean shutdown, not a crash.
        #
        # joy_teleop additionally exits 1 on jazzy specifically: its SIGINT handler calls
        # rclpy.shutdown() after rclpy's own signal handler already did, raising RCLError
        # mid-shutdown. The same upstream package is clean on kilted, so this is a
        # jazzy-specific quirk in code we don't own, not a regression in ours.
        assert_clean_exits(self, proc_info, proc_output, {'joy_teleop': [1]})
