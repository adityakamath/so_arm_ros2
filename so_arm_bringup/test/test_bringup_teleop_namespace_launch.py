#!/usr/bin/env python3
"""
Test namespace and TF prefixes on the follower with the teleop launch.

launch_testing integration test for the `namespace` option of follower.launch.py (teleop mode)
and so_arm_bringup's teleop.launch.py, pushed into /arm1 together.

Regression guard for a real bug: the composite used to push the namespace itself *and* let each
included launch push it again (included launches inherit the parent's configuration), putting
every node under /arm1/arm1. Uses use_mock:=true, so it needs sts_hardware_interface built.
"""

import time
import unittest

import launch
import launch.actions
import launch.substitutions
from launch_ros.actions import PushRosNamespace
import launch_ros.substitutions
from launch_test_support import controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

_NAMESPACE = 'arm1'


@pytest.mark.launch_test
@launch_testing.parametrize('parent_namespace', ['fleet'])  # parent and own namespace
def generate_test_description(parent_namespace):
    def include(package, name, **arguments):
        return launch.actions.IncludeLaunchDescription(
            launch.launch_description_sources.PythonLaunchDescriptionSource(
                launch.substitutions.PathJoinSubstitution(
                    [launch_ros.substitutions.FindPackageShare(package), 'launch', name]
                )
            ),
            launch_arguments=arguments.items(),
        )

    follower = include(
        'so_arm_bringup',
        'follower.launch.py',
        model='so101',
        use_mock='true',
        wrist_camera='false',
        namespace=_NAMESPACE,
        moveit='false',
        use_leader='false',
    )
    teleop = include('so_arm_bringup', 'teleop.launch.py', model='so101', namespace=_NAMESPACE)
    stack = launch.actions.GroupAction([PushRosNamespace(parent_namespace), follower, teleop])
    return launch.LaunchDescription([stack, launch_testing.actions.ReadyToTest()]), {}


class TestNamespacedStack(unittest.TestCase):

    @classmethod
    def setUpClass(cls, parent_namespace):
        cls._namespace = f'{parent_namespace}/{_NAMESPACE}' if parent_namespace else _NAMESPACE
        cls._node = make_node('test_bringup_teleop_namespace')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def _node_namespaces(self, name):
        return [ns for n, ns in self._node.get_node_names_and_namespaces() if n == name]

    def test_nodes_are_namespaced_exactly_once(self):
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and f'/{self._namespace}' not in self._node_namespaces(
            'controller_manager'
        ):
            rclpy.spin_once(self._node, timeout_sec=0.5)
        self.assertIn(f'/{self._namespace}', self._node_namespaces('controller_manager'))
        doubled = [
            ns
            for _, ns in self._node.get_node_names_and_namespaces()
            if ns.startswith(f'/{self._namespace}/{_NAMESPACE}')
        ]
        self.assertEqual(doubled, [], f'nodes were namespaced twice: {doubled}')
        self.assertNotIn(
            '/',
            self._node_namespaces('controller_manager'),
            'a controller_manager also exists outside the namespace',
        )

    def test_controllers_become_active_under_the_namespace(self):
        want = {'joint_state_broadcaster': 'active', 'so_arm_controller': 'active'}
        states = controller_states(self._node, want, namespace=self._namespace)
        active = {name for name, state in states.items() if state == 'active'}
        self.assertTrue(set(want) <= active, f'not active under /{_NAMESPACE}: {states}')

    def test_joint_states_are_published_under_the_namespace(self):
        _, msg = wait_for_message(
            JointState,
            self._node,
            f'/{self._namespace}/joint_states',
            time_to_wait=30.0,
            qos_profile=10,
        )
        self.assertIsNotNone(msg, f'/{self._namespace}/joint_states never published')
        self.assertIn('shoulder_pan_joint', msg.name)

    def test_tf_frames_carry_the_namespace_prefix(self):
        # The global /tf: tf2's broadcaster publishes there whatever the node's namespace, which
        # is exactly why frame_prefix exists - arms are told apart by frame name, not by topic.
        # (The dynamic /tf, not /tf_static: a late subscriber's view of that latched topic
        # is unreliable, while joint transforms are republished continuously.)
        _, msg = wait_for_message(TFMessage, self._node, '/tf', time_to_wait=30.0, qos_profile=10)
        self.assertIsNotNone(msg, '/tf never published')
        frames = {t.child_frame_id for t in msg.transforms}
        self.assertTrue(frames, 'no transforms published')
        unprefixed = {f for f in frames if not f.startswith(f'{_NAMESPACE}/')}
        self.assertEqual(unprefixed, set(), f'frames without the "{_NAMESPACE}/" prefix')
