#!/usr/bin/env python3
"""
launch_testing integration test for control.launch.py.

Uses use_mock:=true (sts_hardware_interface's own enable_mock_mode) against the default
ros2_control_hardware_type:=real, so this exercises the actual hardware plugin without a
real serial port or real servos. Requires sts_hardware_interface to be built.

Exercises the real end-to-end path a user actually runs: robot_state_publisher ->
controller_manager -> joint_state_broadcaster/state_interfaces_broadcaster/so_arm_controller
(arm + gripper) ->
joint_trajectory_bridge, including the self-collision checker built from the real URDF/meshes.
"""

import time
import unittest

import launch
import launch.actions
import launch.substitutions
import launch_ros.substitutions
from launch_test_support import assert_clean_exits, controller_states, make_node
import launch_testing
import launch_testing.actions
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

_JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
    'gripper_joint',
]

# robot_state_publisher publishes /robot_description exactly once, transient-local - a plain
# volatile subscriber that connects any time after that (which every test node here does) would
# never see it. Matches control.launch.py's own robot_description_qos.
_ROBOT_DESCRIPTION_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


@pytest.mark.launch_test
def generate_test_description():
    control_launch = launch.substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('so_arm_control'),
            'launch',
            'control.launch.py',
        ]
    )
    control = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(control_launch),
        launch_arguments={
            'model': 'so101',
            'use_mock': 'true',
        }.items(),
    )
    return launch.LaunchDescription(
        [
            control,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


def _collect_messages(node, topic, msg_type, duration, after_subscribed=None):
    """
    Collect topic messages and optionally trigger work after a publisher is matched.

    If after_subscribed is given, it's called (e.g. to publish a one-shot trigger message)
    only once this subscription has actually matched a publisher on the topic - otherwise a
    trigger fired immediately after create_subscription() can beat discovery and never be
    seen, since nothing here re-sends it.
    """
    received = []
    sub = node.create_subscription(msg_type, topic, received.append, 10)
    if after_subscribed is not None:
        deadline = time.monotonic() + 10.0
        while sub.get_publisher_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        after_subscribed()
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_subscription(sub)
    return received


class TestControlStackComesUp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_control_launch')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_robot_description_is_published(self):
        _, msg = wait_for_message(
            String,
            self._node,
            '/robot_description',
            time_to_wait=30.0,
            qos_profile=_ROBOT_DESCRIPTION_QOS,
        )
        self.assertIsNotNone(msg, '/robot_description never published')
        self.assertIn('robot', msg.data)

    def test_joint_states_are_published(self):
        _, msg = wait_for_message(
            JointState, self._node, '/joint_states', time_to_wait=30.0, qos_profile=10
        )
        self.assertIsNotNone(msg, '/joint_states never published')
        self.assertTrue(set(_JOINT_NAMES) <= set(msg.name))

    def test_teleop_mode_controllers_become_active(self):
        """Check that the default teleop controller becomes active for all bridge joints."""
        want = {
            'joint_state_broadcaster': 'active',
            'state_interfaces_broadcaster': 'active',
            'so_arm_controller': 'active',
            'droop_compensator': 'active',
        }
        states = controller_states(self._node, want=want)
        for name, state in want.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')

    def test_moveit_mode_controllers_are_loaded_but_inactive(self):
        """
        Keep MoveIt controllers inactive while teleop owns their joints.

        They command the same joints as so_arm_controller, so they must not be active in the
        default mode - that is what keeps teleop, record/replay and the bridge unaffected.
        """
        want = {
            'arm_trajectory_controller': 'inactive',
            'forward_position_controller': 'inactive',
            'gripper_controller': 'inactive',
        }
        states = controller_states(self._node, want=want)
        for name, state in want.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')


class TestJointTrajectoryBridgeIntegration(unittest.TestCase):
    """Runs after TestControlStackComesUp (unittest file order); still waits defensively."""

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_control_launch')
        cls._pub = cls._node.create_publisher(JointState, '/joint_commands', 10)
        # Give the bridge's self-collision checker (mesh loading, ~5s) time to become ready -
        # observed via its own log in manual testing; there's no topic/service to poll for this
        # directly, so a generous fixed wait is the simplest reliable option here.
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and cls._pub.get_subscription_count() == 0:
            rclpy.spin_once(cls._node, timeout_sec=0.2)
        time.sleep(8.0)

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def _publish_target(self, **joint_overrides):
        positions = dict.fromkeys(_JOINT_NAMES, 0.0)
        positions.update(joint_overrides)
        msg = JointState(name=_JOINT_NAMES, position=[positions[n] for n in _JOINT_NAMES])
        self._pub.publish(msg)

    def test_safe_target_is_forwarded(self):
        # Republish until the bridge forwards: a single message can arrive before its
        # self-collision checker is ready (it was dropped on a slow CI runner), and a fixed
        # sleep in setUpClass cannot know when that is.
        messages = []
        sub = self._node.create_subscription(
            JointTrajectory, '/so_arm_controller/joint_trajectory', messages.append, 10
        )
        try:
            deadline = time.monotonic() + 30.0
            while not messages and time.monotonic() < deadline:
                self._publish_target(shoulder_pan_joint=0.1)
                end = time.monotonic() + 1.0
                while not messages and time.monotonic() < end:
                    rclpy.spin_once(self._node, timeout_sec=0.2)
        finally:
            self._node.destroy_subscription(sub)
        self.assertTrue(messages, 'no /so_arm_controller/joint_trajectory published')

    def test_self_colliding_target_is_not_forwarded_unclamped(self):
        """A real self-collision: shoulder_lift -1.5, elbow_flex -1.57 (see the checker tests)."""
        messages = _collect_messages(
            self._node,
            '/so_arm_controller/joint_trajectory',
            JointTrajectory,
            duration=3.0,
            after_subscribed=lambda: self._publish_target(
                shoulder_lift_joint=-1.5, elbow_flex_joint=-1.57
            ),
        )
        for msg in messages:
            positions = dict(zip(msg.joint_names, msg.points[-1].positions))
            lift, elbow = positions['shoulder_lift_joint'], positions['elbow_flex_joint']
            self.assertTrue(
                lift > -1.48 or elbow > -1.55,
                f'shoulder_lift_joint={lift}, elbow_flex_joint={elbow} were forwarded essentially '
                'unclamped into a known self-collision pose',
            )


class TestDroopCompensatorIntegration(unittest.TestCase):
    """
    Check compensation offsets through mock hardware that echoes joint commands.

    The compensator is chained in front of the (mock) hardware, which echoes its command back as
    the joint state: switching it on shifts the settled arm joints by the offset, within the cap.
    """

    TARGET = {'shoulder_lift_joint': 1.2, 'elbow_flex_joint': -1.2, 'wrist_flex_joint': -0.3}

    @classmethod
    def setUpClass(cls):
        cls._node = make_node('test_control_launch_droop')
        cls._pub = cls._node.create_publisher(JointState, '/joint_commands', 10)
        cls._set = cls._node.create_client(SetParameters, '/droop_compensator/set_parameters')
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and cls._pub.get_subscription_count() == 0:
            rclpy.spin_once(cls._node, timeout_sec=0.2)
        time.sleep(8.0)

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def _enable(self, enabled):
        self.assertTrue(self._set.wait_for_service(timeout_sec=10.0))
        request = SetParameters.Request(
            parameters=[
                Parameter(
                    name='enabled',
                    value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=enabled),
                )
            ]
        )
        future = self._set.call_async(request)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=5.0)
        self.assertTrue(future.result().results[0].successful)

    def _settled(self):
        positions = dict.fromkeys(_JOINT_NAMES, 0.0)
        positions.update(self.TARGET)
        samples = []

        def publish():
            self._pub.publish(
                JointState(name=_JOINT_NAMES, position=[positions[n] for n in _JOINT_NAMES])
            )

        # The arm starts at the rest pose, away from TARGET, and the bridge drops commands until
        # its self-collision checker is ready: keep commanding until the arm has got there, so
        # the samples below are of a settled arm and not of one still on its way.
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            latest = _collect_messages(
                self._node, '/joint_states', JointState, duration=1.0, after_subscribed=publish
            )
            if latest:
                last = dict(zip(latest[-1].name, latest[-1].position))
                if all(abs(last[joint] - value) < 0.2 for joint, value in self.TARGET.items()):
                    break
        for _ in range(4):  # the bridge rate-limits, so keep commanding while it settles
            for msg in _collect_messages(
                self._node, '/joint_states', JointState, duration=2.0, after_subscribed=publish
            ):
                samples.append(dict(zip(msg.name, msg.position)))
        tail = samples[-10:]
        return {joint: sum(s[joint] for s in tail) / len(tail) for joint in self.TARGET}

    def test_enabling_it_offsets_the_arm_joints_within_the_cap(self):
        self._enable(False)
        off = self._settled()
        self._enable(True)
        try:
            on = self._settled()
        finally:
            self._enable(False)
        shifts = {joint: abs(on[joint] - off[joint]) for joint in self.TARGET}
        self.assertGreater(max(shifts.values()), 0.002, f'compensator changed nothing: {shifts}')
        for joint, shift in shifts.items():
            self.assertLessEqual(
                shift, 0.1 + 0.01, f'{joint} shifted {shift} rad, over max_offset'
            )


@launch_testing.post_shutdown_test()
class TestProcessExit(unittest.TestCase):

    def test_exit_codes(self, proc_info, proc_output):
        # control.launch.py is control-only now (no teleop.launch.py, no joy_teleop) - see
        # so_arm_bringup's test_bringup_teleop_launch.py for the composed-stack exit-code test that
        # tolerates joy_teleop's own quirks.
        assert_clean_exits(self, proc_info, proc_output)
