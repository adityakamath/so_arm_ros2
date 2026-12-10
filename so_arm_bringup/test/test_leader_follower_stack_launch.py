"""Start two mock arms together and verify controller startup and live tracking."""

import time
import unittest

import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_test_support import controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


@pytest.mark.launch_test
@launch_testing.parametrize('six_dof', ['false', 'true'])
def generate_test_description(six_dof):
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('so_arm_bringup'),
                    'launch',
                    'leader_follower.launch.py',
                ]
            )
        ),
        launch_arguments={
            '6dof': six_dof,
            'leader_use_mock': 'true',
            'follower_use_mock': 'true',
        }.items(),
    )
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()]), {}


class TestLeaderFollower(unittest.TestCase):

    @classmethod
    def setUpClass(cls, six_dof):
        cls.node = make_node('test_leader_follower')
        cls.names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_flex_joint',
            'wrist_flex_joint',
            'wrist_roll_joint',
            'gripper_joint',
        ]
        if six_dof == 'true':
            cls.names.insert(-2, 'wrist_yaw_joint')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()

    def test_00_both_controller_managers_start_without_stagger(self):
        want = {
            'joint_state_broadcaster': 'active',
            'so_arm_controller': 'active',
            'sag_compensator': 'active',
        }
        for namespace in ('leader', 'follower'):
            states = controller_states(self.node, want, namespace, timeout=45)
            self.assertTrue(
                all(states.get(name) == state for name, state in want.items()),
                f'{namespace}: {states}',
            )

    def test_10_follower_tracks_leader_motion(self):
        client = self.node.create_client(SetBool, '/leader/joint_state_switch')
        self.assertTrue(client.wait_for_service(timeout_sec=30))
        future = client.call_async(SetBool.Request(data=True))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done())
        self.assertTrue(future.result().success)
        self.node.destroy_client(client)
        observed = {'leader': {}, 'follower': {}}
        subscriptions = [
            self.node.create_subscription(
                JointState,
                f'/{namespace}/joint_states',
                lambda msg, namespace=namespace: observed[namespace].update(
                    zip(msg.name, msg.position)
                ),
                10,
            )
            for namespace in observed
        ]
        publisher = self.node.create_publisher(JointState, '/leader/joint_commands_gui', 10)
        command = JointState(name=self.names, position=[0.2] + [0.0] * (len(self.names) - 1))
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                publisher.publish(command)
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if all(
                    abs(state.get('shoulder_pan_joint', -1) - 0.2) < 0.04
                    for state in observed.values()
                ):
                    break
            for namespace, state in observed.items():
                self.assertEqual(set(state), set(self.names), namespace)
                self.assertAlmostEqual(state['shoulder_pan_joint'], 0.2, delta=0.04, msg=namespace)
        finally:
            for subscription in subscriptions:
                self.node.destroy_subscription(subscription)
            self.node.destroy_publisher(publisher)
