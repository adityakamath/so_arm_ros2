#!/usr/bin/env python3
"""
launch_testing integration test for servo.launch.py, the single-command MoveIt Servo bringup: the
control stack comes up directly in the `servo` controller mode (forward_position_controller
active, no trajectory or teleop controller) and no teleop or record/replay nodes run. Uses
use_mock:=true, so it needs sts_hardware_interface built, and is skipped without MoveIt installed.
Servo's jogging itself is covered by so_arm_moveit's own launch tests.
"""

import unittest

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
import launch_testing
import launch_testing.actions
import pytest
from so_arm_control.so_arm_utils.launch_test_support import controller_states, make_node

for _package in ('moveit_ros_move_group', 'moveit_servo', 'moveit_kinematics',
                 'moveit_planners_ompl', 'moveit_simple_controller_manager', 'so_arm_moveit'):
    try:
        get_package_prefix(_package)
    except PackageNotFoundError:
        pytest.skip(f'{_package} is not installed', allow_module_level=True)

SERVO_MODE = {
    'joint_state_broadcaster': 'active', 'forward_position_controller': 'active',
    'so_arm_controller': 'inactive', 'arm_trajectory_controller': 'inactive',
}


@pytest.mark.launch_test
def generate_test_description():
    servo_launch = launch.substitutions.PathJoinSubstitution([
        launch_ros.substitutions.FindPackageShare('so_arm_bringup'), 'launch',
        'servo.launch.py',
    ])
    servo = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(servo_launch),
        # No camera hardware in CI and no display for RViz.
        launch_arguments={
            'model': 'so101', 'use_mock': 'true', 'wrist_camera': 'false', 'rviz': 'false',
        }.items(),
    )
    return launch.LaunchDescription([servo, launch_testing.actions.ReadyToTest()]), {}


class TestServoBringup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_bringup_servo')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_control_stack_starts_in_servo_mode(self):
        states = controller_states(self._node, SERVO_MODE, timeout=90.0)
        for name, state in SERVO_MODE.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')

    def test_no_teleop_nodes(self):
        names = {n for n, _ in self._node.get_node_names_and_namespaces()}
        self.assertFalse(
            names & {'teleop_ik_node', 'record_replay_node', 'joint_state_switch_node'},
            f'teleop nodes are running in the Servo bringup: {names}')
