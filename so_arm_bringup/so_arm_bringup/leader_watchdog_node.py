#!/usr/bin/env python3
"""
Send the follower back to the rest pose when its leader stops publishing.

follower.launch.py starts this next to the joint_state_switch_node that feeds the leader's joint
states to the bridge. The node watches /leader/joint_states and publishes:

- `leader_lost` (latched Bool): true once the leader has been silent for `timeout` seconds. It is
  the status topic of the switch's higher-priority `rest` input, so while it is true the switch
  forwards `leader_rest_pose` instead of the leader (still through the bridge's limits and
  self-collision check);
- `leader_rest_pose` (JointState, `rate` Hz): the rest pose for the arm joints, with the gripper
  left at the last position the leader sent (it may be holding something).

Before the first leader message nothing is lost: the follower is already at rest. After a loss the
leader is followed again once it has published steadily for `resume_after` seconds, so a flapping
link doesn't make the arm jump between rest and the leader.

A leader that is still publishing frozen values (the driver keeps the last state while it retries a
broken serial link) looks alive here until the driver gives up and stops publishing.
"""

import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from so_arm_control.utilities.ros import LATCHED_BOOL_QOS, spin_and_shutdown
from std_msgs.msg import Bool
import yaml

GRIPPER_JOINT = 'gripper_joint'
LEADER_JOINT_STATES = '/leader/joint_states'
ARM_JOINTS = (
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
)


class LeaderWatchdog:
    """Decide from message times whether the leader is lost; no ROS, so it is unit-testable."""

    def __init__(self, timeout: float, resume_after: float):
        self._timeout = timeout
        self._resume_after = resume_after
        self._last = None  # time of the last message
        self._steady_since = None  # start of the current unbroken run of messages
        self.lost = False

    def on_message(self, now: float) -> None:
        if self._last is None or now - self._last > self._timeout:
            self._steady_since = now
        self._last = now

    def tick(self, now: float) -> bool:
        """Update and return whether the leader is lost."""
        if self._last is None:
            return False  # never seen: the follower is already at rest
        silent = now - self._last > self._timeout
        if silent:
            self.lost = True
        elif self.lost and now - self._steady_since >= self._resume_after:
            self.lost = False
        return self.lost


def rest_positions(urdf_config: dict) -> dict:
    """The arm joints' rest pose: urdf_config.yaml's start pose, or zero where it has none."""
    return {
        joint: float(urdf_config.get(f'{joint.removesuffix("_joint")}_initial_position', 0.0))
        for joint in ARM_JOINTS
    }


class LeaderWatchdogNode(Node):
    """Publish `leader_lost` and the rest pose that the switch falls back to."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('leader_watchdog_node', parameter_overrides=parameter_overrides)
        self.declare_parameter('leader_topic', LEADER_JOINT_STATES)
        self.declare_parameter('timeout', 1.0)  # s of silence before the leader counts as lost
        self.declare_parameter('resume_after', 2.0)  # s of steady messages before following again
        self.declare_parameter('rest_topic', 'leader_rest_pose')
        self.declare_parameter('lost_topic', 'leader_lost')
        self.declare_parameter('rate', 10.0)  # Hz, rest pose and silence check
        # tracking_manager_node's latched `tracking_active`: the leader only counts as lost while
        # the arm tracks (a non-tracking leader may be off or unplugged). '' = always.
        self.declare_parameter('tracking_topic', 'tracking_active')
        # ... and only while the leader is the selected source (joint_state_switch_node's latched
        # `<own_service>_active`, here `use_leader_active`). '' = ignore.
        self.declare_parameter('selected_topic', 'use_leader_active')

        timeout = float(self.get_parameter('timeout').value)
        self._watchdog = LeaderWatchdog(timeout, float(self.get_parameter('resume_after').value))
        share = get_package_share_directory('so_arm_description')
        with open(f'{share}/config/urdf_config.yaml') as stream:
            self._rest = rest_positions(yaml.safe_load(stream))
        self._gripper = 0.0  # the last gripper position the leader sent
        tracking_topic = self.get_parameter('tracking_topic').value
        selected_topic = self.get_parameter('selected_topic').value
        self._tracking = not tracking_topic
        self._selected = not selected_topic
        self._lost_published = False
        if tracking_topic:
            self.create_subscription(Bool, tracking_topic, self._on_tracking, LATCHED_BOOL_QOS)
        if selected_topic:
            self.create_subscription(Bool, selected_topic, self._on_selected, LATCHED_BOOL_QOS)

        self.create_subscription(
            JointState, self.get_parameter('leader_topic').value, self._on_leader, 10
        )
        self._rest_pub = self.create_publisher(
            JointState, self.get_parameter('rest_topic').value, 10
        )
        self._lost_pub = self.create_publisher(
            Bool, self.get_parameter('lost_topic').value, LATCHED_BOOL_QOS
        )
        self._lost_pub.publish(Bool(data=False))
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._on_timer)
        self.get_logger().info(
            f'Watching {self.get_parameter("leader_topic").value}: after {timeout:g} s of silence '
            f'the follower returns to rest {self._rest}'
        )

    def _on_leader(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        if GRIPPER_JOINT in positions:
            self._gripper = positions[GRIPPER_JOINT]
        self._watchdog.on_message(time.monotonic())

    def _on_tracking(self, msg: Bool) -> None:
        self._tracking = msg.data

    def _on_selected(self, msg: Bool) -> None:
        self._selected = msg.data

    def _on_timer(self) -> None:
        # The silence check always runs, so a leader that went quiet while MoveIt was in control is already
        # known to be lost the moment tracking starts.
        lost = self._watchdog.tick(time.monotonic()) and self._tracking and self._selected
        if lost != self._lost_published:
            self._lost_published = lost
            self._lost_pub.publish(Bool(data=lost))
            if lost:
                self.get_logger().warning('Leader joint states stopped - returning to rest.')
            else:
                self.get_logger().info('Leader is publishing again - following it.')
        rest = JointState()
        rest.header.stamp = self.get_clock().now().to_msg()
        rest.name = [*self._rest, GRIPPER_JOINT]
        rest.position = [*self._rest.values(), self._gripper]
        self._rest_pub.publish(rest)


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(LeaderWatchdogNode())


if __name__ == '__main__':
    main()
