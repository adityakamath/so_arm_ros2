#!/usr/bin/env python3
"""
Test composed teleop bringup and recording with mock hardware.

launch_testing integration test for teleop.launch.py, the composed control+teleop stack - uses
use_mock:=true against ros2_control_hardware_type:=real (requires sts_hardware_interface
built). Covers the composition itself and the record/replay filesystem round trip.
"""

import os
import shutil
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import assert_clean_exits, controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from std_srvs.srv import SetBool, Trigger

# recordings_dir isn't exposed as a launch arg, so this writes into the real recordings dir -
# clean up whatever new bag directories appear, below.
_WS_ROOT = os.path.dirname(os.path.dirname(get_package_prefix('so_arm_bringup')))
_REAL_RECORDINGS_DIR = os.path.join(_WS_ROOT, 'src', 'so_arm_ros2', 'so_arm_bringup', 'recordings')


@pytest.mark.launch_test
def generate_test_description():
    so_arm_launch = launch.substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('so_arm_bringup'),
            'launch',
            'teleop.launch.py',
        ]
    )
    so_arm = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(so_arm_launch),
        # wrist_camera:=false - no camera hardware in CI; this test covers the record/replay +
        # teleop composition, not the camera.
        launch_arguments={
            'model': 'so101',
            'use_mock': 'true',
            'wrist_camera': 'false',
        }.items(),
    )
    return launch.LaunchDescription(
        [
            so_arm,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


class TestComposedStackComesUp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_bringup_teleop')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_record_service_available(self):
        client = self._node.create_client(SetBool, '/record')
        self.assertTrue(client.wait_for_service(timeout_sec=30.0), '/record never available')

    def test_replay_service_available(self):
        client = self._node.create_client(SetBool, '/replay')
        self.assertTrue(client.wait_for_service(timeout_sec=30.0), '/replay never available')

    def test_teleop_stack_is_up(self):
        client = self._node.create_client(Trigger, '/joint_state_switch_toggle')
        self.assertTrue(
            client.wait_for_service(timeout_sec=30.0),
            '/joint_state_switch_toggle (from teleop.launch.py) never available',
        )


class TestRecordingIntegration(unittest.TestCase):
    """Round-trips /record against the real filesystem's recordings_dir, cleaning up after."""

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_bringup_teleop')
        cls._client = cls._node.create_client(SetBool, '/record')
        assert cls._client.wait_for_service(timeout_sec=30.0), '/record never available'
        # Wait for the whole spawner sequence, inactive controllers included: ending the test
        # while a spawner still runs gets it killed (-9) at shutdown.
        cls._controllers = {
            'joint_state_broadcaster': 'active',
            'state_interfaces_broadcaster': 'active',
            'so_arm_controller': 'active',
            'droop_compensator': 'active',
            'arm_trajectory_controller': 'inactive',
            'forward_position_controller': 'inactive',
            'gripper_controller': 'inactive',
        }
        states = controller_states(cls._node, cls._controllers, timeout=90.0)
        assert all(states.get(k) == v for k, v in cls._controllers.items()), states

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def _call(self, data):
        future = self._client.call_async(SetBool.Request(data=data))
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
        return future.result()

    def test_start_stop_writes_a_bag(self):
        before = (
            set(os.listdir(_REAL_RECORDINGS_DIR)) if os.path.isdir(_REAL_RECORDINGS_DIR) else set()
        )

        start = self._call(True)
        self.assertTrue(start is not None and start.success, getattr(start, 'message', None))
        # Let a few /joint_states ticks land before stopping, so the bag isn't empty.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.2)
        stop = self._call(False)
        self.assertTrue(stop is not None and stop.success, getattr(stop, 'message', None))

        after = set(os.listdir(_REAL_RECORDINGS_DIR))
        new_recordings = after - before
        try:
            self.assertEqual(
                len(new_recordings),
                1,
                f'expected one new recording, found {new_recordings}',
            )
            bag_dir = os.path.join(_REAL_RECORDINGS_DIR, next(iter(new_recordings)))
            self.assertTrue(os.path.isfile(os.path.join(bag_dir, 'metadata.yaml')))
        finally:
            for name in new_recordings:
                shutil.rmtree(os.path.join(_REAL_RECORDINGS_DIR, name), ignore_errors=True)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        # -2 (SIGINT): this stack's own nodes catch it and exit 0 via spin_and_shutdown, but
        # joy_teleop exits with the raw signal - see test_teleop_launch.py for the same quirk.
        assert_clean_exits(self, proc_info, proc_output, {'joy_teleop': [1]})
