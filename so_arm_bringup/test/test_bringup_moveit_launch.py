#!/usr/bin/env python3
"""
Test composed MoveIt bringup with mock hardware.

launch_testing integration test for follower.launch.py, the single-command MoveIt bringup: the
control stack comes up directly in the `moveit` controller mode (no teleop controller active), no
teleop or record/replay nodes run, and move_group serves /move_action. Uses use_mock:=true, so it
needs sts_hardware_interface built, and is skipped without MoveIt installed. The planning,
namespacing and Servo behaviour themselves are covered by so_arm_moveit's own launch tests.
"""

import unittest

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
from rclpy.action import ActionClient

for _package in (
    'moveit_ros_move_group',
    'moveit_kinematics',
    'moveit_planners_ompl',
    'moveit_simple_controller_manager',
    'moveit_msgs',
    'so_arm_moveit',
):
    try:
        get_package_prefix(_package)
    except PackageNotFoundError:
        pytest.skip(f'{_package} is not installed', allow_module_level=True)

from moveit_msgs.action import MoveGroup  # noqa: E402, I100 - optional dependency checked above

MODES = {
    'moveit': {
        'joint_state_broadcaster': 'active',
        'arm_trajectory_controller': 'active',
        'gripper_controller': 'active',
        'so_arm_controller': 'inactive',
        'forward_position_controller': 'inactive',
    },
}


@pytest.mark.launch_test
@launch_testing.parametrize('mode', list(MODES))
def generate_test_description(mode):
    bringup = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare('so_arm_bringup'),
                    'launch',
                    'follower.launch.py',
                ]
            )
        ),
        # No camera hardware in CI and no display for RViz.
        launch_arguments={
            'model': 'so101',
            'use_mock': 'true',
            'wrist_camera': 'false',
        }.items(),
    )
    return launch.LaunchDescription([bringup, launch_testing.actions.ReadyToTest()]), {}


class TestMoveitBringup(unittest.TestCase):

    @classmethod
    def setUpClass(cls, mode):
        cls._node = make_node('test_bringup_moveit')
        cls._want = MODES[mode]

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_control_stack_starts_in_the_matching_mode(self):
        states = controller_states(self._node, self._want, timeout=90.0)
        for name, state in self._want.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')

    def test_move_group_serves_move_action(self):
        # Wait for the service and controllers rather than assuming a startup duration.
        client = ActionClient(self._node, MoveGroup, '/move_action')
        self.assertTrue(client.wait_for_server(timeout_sec=120.0), '/move_action never came up')

    def test_no_teleop_nodes(self):
        names = {n for n, _ in self._node.get_node_names_and_namespaces()}
        self.assertFalse(
            # joint_state_switch_node is not teleop here: the follower runs it for tracking.
            names & {'teleop_ik_node', 'record_replay_node'},
            f'teleop nodes are running in the MoveIt bringup: {names}',
        )
