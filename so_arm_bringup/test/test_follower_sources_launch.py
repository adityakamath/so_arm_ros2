#!/usr/bin/env python3
"""
Test the follower's two teleop sources on the mock arm, as the workflow describes them.

follower.launch.py runs with moveit:=false use_leader:=false (your own node is the source), and the
test plays the leader and the node on joint_commands_ext with fake publishers on shoulder_pan:

- no publisher at all: the arm goes to the rest pose;
- joint_commands_ext publishes: the arm follows it; it stops: the arm goes back to rest;
- use_leader true and no leader: rest; a leader appears: the arm follows it; it stops: rest;
- the target marker is always there: without teleop_ik_node it sits on the end effector;
- a simulated /joy uses config/joy_teleop.yaml to flip use_leader, moveit and the e-stop;
  a stick publishes target_teleop only while its configured deadman is held.

Needs sts_hardware_interface built, and is skipped without MoveIt installed (the follower starts
it). No hardware, no joy node and no camera are used.
"""

import time
import unittest
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError,
)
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
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, Joy
from service_msgs.msg import ServiceEventInfo
from so_arm_control.utilities.ros import STATE_SERVICE_QOS
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBool_Event
import tf2_ros
from visualization_msgs.msg import Marker
import yaml

for _package in ('moveit_ros_move_group', 'moveit_kinematics', 'so_arm_moveit'):
    try:
        get_package_prefix(_package)
    except PackageNotFoundError:
        pytest.skip(f'{_package} is not installed', allow_module_level=True)

JOINT = 'shoulder_pan_joint'
TARGET = 0.5  # rad, inside the limits; the rest pose of the pan is 0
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
            'moveit': 'false',
            'use_leader': 'false',
        }.items(),
    )
    return launch.LaunchDescription([follower, launch_testing.actions.ReadyToTest()]), {}


class TestFollowerSources(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        config_path = (
            Path(get_package_share_directory('so_arm_bringup')) / 'config' / 'joy_teleop.yaml'
        )
        cls._joy_params = yaml.safe_load(config_path.read_text(encoding='utf-8'))[
            '/**/joy_teleop'
        ]['ros__parameters']
        cls._node = make_node('test_follower_sources')
        states = controller_states(cls._node, {'so_arm_controller': 'active'}, timeout=90.0)
        assert states.get('so_arm_controller') == 'active', states
        cls._pan = None
        cls._fallback = None
        cls._publishing = set()
        cls._marker = None
        cls._tf_buffer = tf2_ros.Buffer()
        cls._tf_listener = tf2_ros.TransformListener(cls._tf_buffer, cls._node)
        cls._node.create_subscription(Marker, '/ik_target_marker', cls._on_marker, 10)
        cls._node.create_subscription(JointState, '/joint_states', cls._on_state, 10)
        cls._node.create_subscription(Bool, '/fallback_active', cls._on_fallback, LATCHED)
        cls._pubs = {
            'leader': cls._node.create_publisher(JointState, '/leader/joint_states', 10),
            'ext': cls._node.create_publisher(JointState, '/joint_commands_ext', 10),
        }
        cls._timer = cls._node.create_timer(0.05, cls._publish)

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    @classmethod
    def _on_state(cls, msg):
        if JOINT in msg.name:
            cls._pan = msg.position[msg.name.index(JOINT)]

    @classmethod
    def _on_marker(cls, msg):
        cls._marker = msg

    @classmethod
    def _on_fallback(cls, msg):
        cls._fallback = msg.data

    @classmethod
    def _publish(cls):
        for source in cls._publishing:
            cls._pubs[source].publish(JointState(name=[JOINT], position=[TARGET]))

    def _spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self._node, timeout_sec=0.05)
        return predicate()

    def _use_leader(self, value):
        client = self._node.create_client(SetBool, '/use_leader')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=30.0))
            future = client.call_async(SetBool.Request(data=value))
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
            self.assertTrue(future.done() and future.result().success, future.result())
        finally:
            self._node.destroy_client(client)

    def _at_rest(self, timeout=15.0):
        return self._spin_until(lambda: self._pan is not None and abs(self._pan) < 0.03, timeout)

    def _follows(self, timeout=15.0):
        return self._spin_until(
            lambda: self._pan is not None and abs(self._pan - TARGET) < 0.03, timeout
        )

    def test_00_the_target_marker_sits_on_the_end_effector_without_teleop_ik(self):
        # No teleop launch runs here, so there is no `ik_target` frame to follow.
        self.assertTrue(self._spin_until(lambda: self._marker is not None, 30.0), 'no marker')
        self.assertEqual(self._marker.header.frame_id, 'base_footprint')
        self._spin_until(lambda: False, 1.0)  # let the TF buffer fill
        transform = self._tf_buffer.lookup_transform(
            'base_footprint', 'end_effector_link', rclpy.time.Time()
        )
        marker = self._marker.pose.position
        end_effector = transform.transform.translation
        distance = (
            (marker.x - end_effector.x) ** 2
            + (marker.y - end_effector.y) ** 2
            + (marker.z - end_effector.z) ** 2
        ) ** 0.5
        self.assertLess(distance, 0.05, f'marker is {distance:.3f} m from the end effector')

    def test_05_no_source_at_all_means_rest(self):
        self.assertTrue(self._spin_until(lambda: self._fallback is True, 15.0), self._fallback)
        self.assertTrue(self._at_rest(), f'pan={self._pan}')

    def test_10_your_own_node_is_followed_and_losing_it_means_rest(self):
        self._publishing.add('ext')
        self.assertTrue(self._follows(), f'the arm did not follow ext; pan={self._pan}')
        self.assertTrue(self._spin_until(lambda: self._fallback is False, 15.0))
        self._publishing.discard('ext')  # the node stops publishing
        self.assertTrue(self._at_rest(), f'the arm did not return to rest; pan={self._pan}')
        self.assertTrue(self._fallback)

    def test_20_use_leader_with_no_leader_means_rest(self):
        self._publishing.add('ext')
        self.assertTrue(self._follows())
        self._use_leader(True)  # nobody publishes on /leader/joint_states
        self._publishing.discard('ext')
        self.assertTrue(self._at_rest(), f'no leader, but pan={self._pan}')

    def test_30_a_leader_that_appears_is_followed_and_losing_it_means_rest(self):
        self._publishing.add('leader')
        self.assertTrue(self._follows(), f'the arm did not follow the leader; pan={self._pan}')
        self._publishing.discard('leader')
        self.assertTrue(self._at_rest(), f'the leader stopped, but pan={self._pan}')

    def _press(self, *buttons, axes=()):
        joy = self._node.create_publisher(Joy, '/joy', 10)
        try:
            self._spin_until(lambda: False, 0.5)  # let joy_teleop discover the publisher
            axis_count = max(8, max((axis for axis, _ in axes), default=-1) + 1)
            button_count = max(16, max(buttons, default=-1) + 1)
            for held in (True, False):
                msg = Joy(axes=[0.0] * axis_count, buttons=[0] * button_count)
                for button in buttons:
                    msg.buttons[button] = int(held)
                for axis, value in axes:
                    msg.axes[axis] = value if held else 0.0
                joy.publish(msg)
                self._spin_until(lambda: False, 0.3)
        finally:
            self._node.destroy_publisher(joy)

    def _latched(self, topic):
        seen = []
        sub = self._node.create_subscription(Bool, topic, lambda m: seen.append(m.data), LATCHED)
        try:
            self._spin_until(lambda: bool(seen), 5.0)
            return seen[-1] if seen else None
        finally:
            self._node.destroy_subscription(sub)

    def _button_flips(self, buttons, topic, service):
        before = self._latched(topic)
        self.assertIsNotNone(before, f'no {topic}')
        # Each switch service also reports its calls as introspection events, like the e-stop.
        events = []
        sub = self._node.create_subscription(
            SetBool_Event, f'/{service}/service_event', events.append, STATE_SERVICE_QOS
        )
        try:
            self._press(*buttons)
            self.assertTrue(
                self._spin_until(lambda: self._latched(topic) is (not before), 15.0),
                f'buttons {buttons} did not flip {topic} from {before}',
            )
            self.assertTrue(
                self._spin_until(
                    lambda: any(
                        e.info.event_type == ServiceEventInfo.RESPONSE_SENT
                        and e.response
                        and e.response[0].success
                        for e in events
                    ),
                    5.0,
                ),
                f'/{service}/service_event reported no successful call',
            )
            # Visible: no hidden `_service_event` topic is left, so the Foxglove bridge needs no
            # include_hidden.
            topics = {name for name, _ in self._node.get_topic_names_and_types()}
            self.assertIn(f'/{service}/service_event', topics)
            self.assertNotIn(f'/{service}/_service_event', topics)
        finally:
            self._node.destroy_subscription(sub)
        self._press(*buttons)  # and back
        self.assertTrue(self._spin_until(lambda: self._latched(topic) is before, 15.0))

    def test_40_configured_buttons_flip_use_leader(self):
        self._button_flips(
            self._joy_params['use_leader_toggle']['buttons'], 'use_leader_active', 'use_leader'
        )

    def test_41_configured_buttons_flip_moveit(self):
        self._button_flips(self._joy_params['moveit_toggle']['buttons'], 'moveit_active', 'moveit')

    def test_42_configured_buttons_flip_the_e_stop(self):
        self._button_flips(
            self._joy_params['estop_toggle']['buttons'], 'emergency_stop_active', 'emergency_stop'
        )

    def test_43_a_stick_moves_the_target_only_while_deadman_is_held(self):
        teleop = self._joy_params['teleop']
        mapping = teleop['axis_mappings']['twist-linear-x']
        axis = mapping['axis']
        expected = mapping['scale'] + mapping['offset']
        self.assertNotAlmostEqual(expected, 0.0)
        twists = []
        sub = self._node.create_subscription(
            TwistStamped, '/target_teleop', lambda m: twists.append(m.twist.linear.x), 10
        )
        try:
            self._press(axes=[(axis, 1.0)])
            self.assertEqual([t for t in twists if t != 0.0], [])
            self._press(*teleop['deadman_buttons'], axes=[(axis, 1.0)])
            self.assertTrue(any(abs(t - expected) < 1e-6 for t in twists), twists)
        finally:
            self._node.destroy_subscription(sub)


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        # joy_teleop (not this package's code) exits with the raw SIGINT code (-2), or 1 on jazzy:
        # its SIGINT handler calls rclpy.shutdown() after rclpy's own handler already did, raising
        # RCLError mid-shutdown. The same upstream package is clean on kilted, so this is a
        # jazzy-specific quirk in code we do not own, not a regression in ours.
        assert_clean_exits(self, proc_info, proc_output, {'joy_teleop': [1]})
