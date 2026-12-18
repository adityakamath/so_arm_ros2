#!/usr/bin/env python3
"""
Test the source switches of follower.launch.py on the mock arm, with four live fake sources.

follower.launch.py runs with teleop:=true. The test publishes a different shoulder_pan target on
each of the four source topics (leader, joystick, ext, debug) at the same time and calls the
`autonomous`, `use_leader` and `debug` services. Only the chosen source may move the arm, and a
chosen source that is silent must not make the arm jump to another one. Needs
sts_hardware_interface built, and is skipped without MoveIt installed (the follower starts it).
No hardware, no joy node and no camera are used.
"""

import time
import unittest

from ament_index_python.packages import get_package_prefix, PackageNotFoundError
import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import assert_clean_exits, controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

for _package in ('moveit_ros_move_group', 'moveit_kinematics', 'so_arm_moveit'):
    try:
        get_package_prefix(_package)
    except PackageNotFoundError:
        pytest.skip(f'{_package} is not installed', allow_module_level=True)

JOINT = 'shoulder_pan_joint'
TARGETS = {  # a distinct pan angle per source (rad), inside the joint limits
    'leader': 0.2,
    'joystick': 0.4,
    'ext': 0.6,
    'debug': 0.8,
}
TOPICS = {
    'leader': '/leader/joint_states',
    'joystick': '/joint_commands_joystick',
    'ext': '/joint_commands_ext',
    'debug': '/joint_commands_debug',
}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


@pytest.mark.launch_test
def generate_test_description():
    follower = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(
            launch.substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare('so_arm_bringup'),
                    'launch',
                    'follower.launch.py',
                ]
            )
        ),
        launch_arguments={
            'model': 'so101',
            'use_mock': 'true',
            'wrist_camera': 'false',
            'teleop': 'true',
        }.items(),
    )
    return launch.LaunchDescription([follower, launch_testing.actions.ReadyToTest()]), {}


class TestSourceSelection(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_source_selection')
        states = controller_states(cls._node, {'so_arm_controller': 'active'}, timeout=90.0)
        assert states.get('so_arm_controller') == 'active', states
        cls._pan = None
        cls._chosen = None
        cls._silent = set()
        cls._node.create_subscription(JointState, '/joint_states', cls._on_state, 10)
        cls._node.create_subscription(String, '/teleop_source', cls._on_source, LATCHED)
        cls._pubs = {
            source: cls._node.create_publisher(JointState, topic, 10)
            for source, topic in TOPICS.items()
        }
        cls._timer = cls._node.create_timer(0.05, cls._publish_sources)

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    @classmethod
    def _on_state(cls, msg):
        if JOINT in msg.name:
            cls._pan = msg.position[msg.name.index(JOINT)]

    @classmethod
    def _on_source(cls, msg):
        cls._chosen = msg.data

    @classmethod
    def _publish_sources(cls):
        for source, pub in cls._pubs.items():
            if source in cls._silent:
                continue
            pub.publish(JointState(name=[JOINT], position=[TARGETS[source]]))

    def _spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self._node, timeout_sec=0.05)
        return predicate()

    def _call(self, service_type, name, request=None):
        client = self._node.create_client(service_type, f'/{name}')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=30.0), f'/{name} never available')
            future = client.call_async(request or service_type.Request())
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
            self.assertTrue(future.done(), f'/{name} did not answer')
            return future.result()
        finally:
            self._node.destroy_client(client)

    def _set(self, name, value):
        response = self._call(SetBool, name, SetBool.Request(data=value))
        self.assertTrue(response.success, response.message)

    def _follows(self, source, timeout=15.0):
        target = TARGETS[source]
        self.assertTrue(
            self._spin_until(
                lambda: self._pan is not None and abs(self._pan - target) < 0.03, timeout
            ),
            f'the arm did not follow {source} ({target}); pan={self._pan}, chosen={self._chosen}',
        )

    def test_00_the_switches_choose_the_source_that_writes(self):
        self._set('autonomous', False)
        self._set('debug', False)
        self._set('use_leader', True)
        self._follows('leader')
        self.assertEqual(self._chosen, 'leader')

        self._set('use_leader', False)
        self._follows('joystick')
        self.assertEqual(self._chosen, 'joystick')

        self._set('debug', True)  # debug outranks leader and joystick
        self._follows('debug')
        self.assertEqual(self._chosen, 'debug')

        self._set('autonomous', True)  # autonomous outranks everything
        self._follows('ext')
        self.assertEqual(self._chosen, 'ext')

        self._set('autonomous', False)  # back to debug, which is still on
        self._follows('debug')

    def test_10_a_switch_set_out_of_mode_is_remembered(self):
        self._set('autonomous', True)
        self._set('debug', False)
        self._set('use_leader', True)  # no effect while autonomous
        self._follows('ext')
        self._set('autonomous', False)
        self._follows('leader')  # the remembered values apply now

    def test_20_the_trigger_toggles_flip_the_switches(self):
        states = {}
        for name in ('autonomous', 'use_leader', 'debug'):
            self._node.create_subscription(
                Bool,
                f'/{name}_active',
                lambda msg, name=name: states.update({name: msg.data}),
                LATCHED,
            )
        self.assertTrue(self._spin_until(lambda: len(states) == 3, 15.0), states)
        for name in ('autonomous', 'use_leader', 'debug'):
            before = states[name]
            response = self._call(Trigger, f'{name}_toggle')
            self.assertTrue(response.success, response.message)
            self.assertTrue(
                self._spin_until(lambda name=name, before=before: states[name] != before, 10.0),
                f'{name}_toggle did not flip {name}',
            )
            self._call(Trigger, f'{name}_toggle')  # back to where it was
            self._spin_until(lambda name=name, before=before: states[name] == before, 10.0)

    def test_30_a_silent_chosen_source_holds_and_does_not_follow_another(self):
        self._set('autonomous', False)
        self._set('debug', True)
        self._follows('debug')
        before = self._pan
        self._silent.add('debug')  # debug_on_stale is `none`: the arm keeps its last value
        try:
            self._spin_until(lambda: False, 3.0)
            self.assertAlmostEqual(self._pan, before, delta=0.03)
        finally:
            self._silent.discard('debug')

    def test_40_the_leader_going_silent_sends_the_arm_to_rest(self):
        self._set('debug', False)
        self._set('use_leader', True)
        self._follows('leader')
        self._silent.add('leader')  # leader_on_stale is `rest`: the pan goes to its rest value
        try:
            self.assertTrue(
                self._spin_until(lambda: abs(self._pan) < 0.03, 15.0),
                f'the arm did not go to rest after the leader stopped; pan={self._pan}',
            )
        finally:
            self._silent.discard('leader')
        self._follows('leader')  # and it follows the leader again once it is steady


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        assert_clean_exits(self, proc_info, proc_output, {'joy_teleop': [1]})
