#!/usr/bin/env python3
"""
Test composed teleop bringup with mock hardware.

launch_testing integration test for teleop.launch.py: follower.launch.py in teleop mode plus
so_arm_control's teleop nodes. Uses use_mock:=true against ros2_control_hardware_type:=real
(requires sts_hardware_interface built) and is skipped without MoveIt installed, because the
follower starts it. No joy_node runs, so the test sends the teleop twist itself.
"""

import time
import unittest

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from geometry_msgs.msg import TwistStamped
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import assert_clean_exits, controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

for _package in ('moveit_ros_move_group', 'moveit_kinematics', 'so_arm_moveit'):
    try:
        get_package_prefix(_package)
    except PackageNotFoundError:
        pytest.skip(f'{_package} is not installed', allow_module_level=True)

ARM_JOINTS = {
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
    'gripper_joint',
}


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
        # wrist_camera:=false - no camera hardware in CI; this test covers the composition, not
        # the camera.
        launch_arguments={
            'model': 'so101',
            'use_mock': 'true',
            'wrist_camera': 'false',
        }.items(),
    )
    return launch.LaunchDescription([so_arm, launch_testing.actions.ReadyToTest()]), {}


class TestComposedStack(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_bringup_teleop')
        # Wait for the whole spawner sequence, inactive controllers included: ending the test
        # while a spawner still runs gets it killed (-9) at shutdown.
        cls._controllers = {
            'joint_state_broadcaster': 'active',
            'state_interfaces_broadcaster': 'active',
            'so_arm_controller': 'active',
            'droop_compensator': 'active',
            'arm_trajectory_controller': 'inactive',
            'gripper_controller': 'inactive',
        }
        states = controller_states(cls._node, cls._controllers, timeout=90.0)
        assert all(states.get(k) == v for k, v in cls._controllers.items()), states

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def _wait(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self._node, timeout_sec=0.1)
        return predicate()

    def test_the_follower_tracks_instead_of_planning(self):
        # teleop:=true: so_arm_controller, not MoveIt's trajectory controller, is in control.
        states = controller_states(self._node, self._controllers, timeout=10.0)
        for name, state in self._controllers.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')

    def test_the_teleop_nodes_are_up_next_to_the_followers_nodes(self):
        expected = {
            'joy_teleop',
            'teleop_ik_node',
            'target_visualizer_node',
            'joint_state_switch_node',
            'bool_toggle_node',
        }
        self.assertTrue(
            self._wait(lambda: expected <= set(self._node.get_node_names()), 30.0),
            f'missing nodes: {expected - set(self._node.get_node_names())}',
        )

    def test_the_joystick_input_is_the_active_one(self):
        seen = []
        self._node.create_subscription(
            String,
            '/active_joint_input',
            lambda msg: seen.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.assertTrue(self._wait(lambda: seen, 30.0), 'no active_joint_input from the switch')
        self.assertEqual(seen[-1], 'joystick')

    def test_ik_publishes_a_full_command_on_joint_commands_joystick(self):
        commands = []
        self._node.create_subscription(
            JointState,
            '/joint_commands_joystick',
            commands.append,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.assertTrue(
            self._wait(lambda: commands, 60.0), 'teleop_ik_node never published a command'
        )
        self.assertEqual(set(commands[-1].name), ARM_JOINTS)

    def test_a_twist_does_not_crash_the_nodes(self):
        pub = self._node.create_publisher(TwistStamped, '/target_teleop', 10)
        self._wait(lambda: pub.get_subscription_count() > 0, 10.0)
        msg = TwistStamped()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.z = 0.05
        for _ in range(10):
            pub.publish(msg)
            rclpy.spin_once(self._node, timeout_sec=0.1)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        # -2 (SIGINT): this stack's own nodes catch it and exit 0 via spin_and_shutdown, but
        # joy_teleop exits with the raw signal - see test_teleop_launch.py for the same quirk.
        assert_clean_exits(self, proc_info, proc_output, {'joy_teleop': [1]})
