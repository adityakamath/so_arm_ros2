#!/usr/bin/env python3
"""
Guard the teleop input: act when the leader, or your own node, is not publishing.

follower.launch.py starts this next to the joint_state_switch_node that feeds the teleop input
to the bridge. The node watches /leader/joint_states and your own node's `joint_commands_ext`
(the one that is the selected source) and publishes:

- `fallback_active` (latched Bool): true while the selected input is lost. It is the status topic
  of the switch's higher-priority `rest` input, so while it is true the switch forwards
  `leader_rest_pose` instead of the input (still through the bridge's limits and self-collision
  check);
- `leader_rest_pose` (JointState, `rate` Hz): the pose to fall back to.

An input is lost once it has been silent for `timeout` seconds. That includes an input that has
never published: with no leader (or no node on `joint_commands_ext`), the follower goes to the rest
pose. It is followed again once it has published steadily for `resume_after` seconds, so a
flapping link doesn't make the arm jump between the fallback pose and the input. The guard only
acts while the arm is in teleop mode, and only on the selected input.

- The leader: the fallback pose is the rest pose, with the gripper left at the last position the
  leader sent (it may be holding something).
- Your own node (`use_leader` off): `ext_on_stale` decides. `rest` (default) goes to the rest
  pose; `hold` keeps the pose measured when the input went silent; `none` does nothing. The
  gripper is left where it is.

The guard reports what it sees as a DiagnosticArray on `/diagnostics`, for diagnostic_aggregator.
To stop the arm when your own node dies, call /emergency_stop from that node.

A leader that is still publishing frozen values (the driver keeps the last state while it retries a
broken serial link) looks alive here until the driver gives up and stops publishing.
"""

import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.utilities import joint_positions, load_urdf_config
from so_arm_control.utilities.ros import (
    LATCHED_BOOL_QOS,
    require_parameter,
    spin_and_shutdown,
)
from std_msgs.msg import Bool

GRIPPER_JOINT = 'gripper_joint'
ON_STALE = ('hold', 'rest', 'none')
LEADER_JOINT_STATES = '/leader/joint_states'


class InputGuard:
    """Decide from message times whether an input is lost; no ROS, so it is unit-testable."""

    def __init__(self, timeout: float, resume_after: float, start: float = 0.0):
        self._timeout = timeout
        self._resume_after = resume_after
        self._start = start  # when watching began: an input that never publishes is lost from here
        self._last = None  # time of the last message
        self._steady_since = None  # start of the current unbroken run of messages
        self.lost = False

    def on_message(self, now: float) -> None:
        if self._last is None or now - self._last > self._timeout:
            self._steady_since = now
        self._last = now

    def tick(self, now: float) -> bool:
        """Update and return whether the input is lost."""
        silent = now - (self._start if self._last is None else self._last) > self._timeout
        if silent:
            self.lost = True
        elif self.lost and now - self._steady_since >= self._resume_after:
            self.lost = False
        return self.lost


def rest_positions(urdf_config: dict, joint_names: list[str]) -> dict:
    """Return the arm joints' rest pose: urdf_config.yaml's start pose, else zero."""
    return {
        joint: float(urdf_config.get(f'{joint.removesuffix("_joint")}_initial_position', 0.0))
        for joint in joint_names if joint != GRIPPER_JOINT
    }


def fallback_pose(
    mode: str, rest: dict, measured: dict, held: dict, gripper: float | None
) -> dict:
    """
    Return the pose the switch's `rest` input publishes while the teleop input is lost.

    `hold` repeats the pose captured when the input went silent (`held`, else what is measured
    now); anything else is the rest pose. The gripper is never moved: it keeps `gripper`, in case
    it holds something.
    """
    pose = dict(held or measured) if mode == 'hold' else dict(rest)
    if gripper is not None:
        pose[GRIPPER_JOINT] = gripper
    return pose


def guard_summary(teleop: bool, selected: str, stale: bool, estop: bool, on_stale: str) -> tuple:
    """Return (level, message) for the teleop diagnostic: 0 OK, 1 WARN, 2 ERROR."""
    if estop:
        return 2, 'e-stop active'
    if not teleop:
        return 0, 'MoveIt is in control'
    if stale:
        return 1, f'{selected} input stale ({on_stale})'
    return 0, f'teleop from {selected}'


class LeaderWatchdogNode(Node):
    """Publish `fallback_active` and the pose the switch falls back to."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('leader_watchdog_node', parameter_overrides=parameter_overrides)
        self.declare_parameter('leader_topic', LEADER_JOINT_STATES)
        self.declare_parameter('ext_topic', 'joint_commands_ext')  # your own node's input
        self.declare_parameter('timeout', 1.0)  # s of silence before an input counts as lost
        self.declare_parameter('resume_after', 2.0)  # s of steady messages before following again
        self.declare_parameter('ext_on_stale', 'rest')  # rest, hold or none: your own node only
        self.declare_parameter('rest_topic', 'leader_rest_pose')
        self.declare_parameter('rate', 10.0)  # Hz, rest pose and silence check
        # teleop_manager_node's latched `moveit_active`, inverted: an input only counts as lost
        # while the arm is in teleop mode (an idle leader may be off or unplugged). '' = always.
        self.declare_parameter('teleop_topic', 'moveit_active')
        self.declare_parameter('teleop_invert', True)  # the Bool means "not teleop"
        # ... and only while the leader is the selected source (joint_state_switch_node's latched
        # `use_leader_active`). '' = ignore.
        self.declare_parameter('selected_topic', 'use_leader_active')
        self.declare_parameter('fallback_topic', 'fallback_active')  # latched: rest input active
        self.declare_parameter('measured_topic', 'joint_states')  # the pose `hold` captures
        self.declare_parameter('estop_status_topic', 'emergency_stop_active')  # reported only
        # Absolute: diagnostics are global, so one aggregator serves every namespace.
        self.declare_parameter('diagnostics_topic', '/diagnostics')
        self.declare_parameter('hardware_id', 'so_arm')  # identifies this arm in diagnostics
        self.declare_parameter('model', 'so101')  # so100 or so101: whose start pose to rest at
        # No default - follower.launch.py passes the bridge's joints.
        self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY)

        timeout = float(self.get_parameter('timeout').value)
        resume_after = float(self.get_parameter('resume_after').value)
        start = time.monotonic()
        self._leader = InputGuard(timeout, resume_after, start)
        self._ext = InputGuard(timeout, resume_after, start)
        share = get_package_share_directory('so_arm_description')
        self._rest = rest_positions(
            load_urdf_config(
                f'{share}/config/urdf_config.yaml', str(self.get_parameter('model').value)
            ),
            require_parameter(self, 'joint_names', array=True),
        )
        self._gripper = None  # the last gripper position the leader sent
        self._teleop_invert = bool(self.get_parameter('teleop_invert').value)
        self._ext_mode = str(self.get_parameter('ext_on_stale').value)
        if self._ext_mode not in ON_STALE:
            raise ValueError(f'ext_on_stale must be one of {ON_STALE}, got {self._ext_mode!r}')
        self._measured = {}
        self._held = {}
        self._ext_stale = False
        self._estop = False
        self._lost_published = False
        self._fallback_published = False

        teleop_topic = self.get_parameter('teleop_topic').value
        selected_topic = self.get_parameter('selected_topic').value
        self._teleop = not teleop_topic
        self._selected = not selected_topic
        if teleop_topic:
            self.create_subscription(Bool, teleop_topic, self._on_teleop, LATCHED_BOOL_QOS)
        if selected_topic:
            self.create_subscription(Bool, selected_topic, self._on_selected, LATCHED_BOOL_QOS)
        self.create_subscription(
            JointState, self.get_parameter('leader_topic').value, self._on_leader, 10
        )
        self.create_subscription(
            JointState, self.get_parameter('ext_topic').value, self._on_ext, 10
        )
        self.create_subscription(
            JointState, self.get_parameter('measured_topic').value, self._on_measured, 10
        )
        self.create_subscription(
            Bool, self.get_parameter('estop_status_topic').value, self._on_estop, LATCHED_BOOL_QOS
        )
        self._fallback_pub = self.create_publisher(
            Bool, self.get_parameter('fallback_topic').value, LATCHED_BOOL_QOS
        )
        self._fallback_pub.publish(Bool(data=False))
        self._rest_pub = self.create_publisher(
            JointState, self.get_parameter('rest_topic').value, 10
        )
        self._status_pub = self.create_publisher(
            DiagnosticArray, self.get_parameter('diagnostics_topic').value, 10
        )
        self.create_timer(
            1.0 / float(self.get_parameter('rate').value),
            self._on_timer,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            f'Watching {self.get_parameter("leader_topic").value}: after {timeout:g} s of silence '
            f'the follower returns to rest {self._rest}'
        )

    def _valid_positions(self, msg: JointState, what: str) -> dict | None:
        try:
            return joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid {what}: {exc}', throttle_duration_sec=5.0
            )
            return None

    def _on_leader(self, msg: JointState) -> None:
        positions = self._valid_positions(msg, 'leader joint state')
        if positions is None:
            return
        if GRIPPER_JOINT in positions:
            self._gripper = positions[GRIPPER_JOINT]
        self._leader.on_message(time.monotonic())

    def _on_ext(self, msg: JointState) -> None:
        if self._valid_positions(msg, 'external joint command') is not None:
            self._ext.on_message(time.monotonic())

    def _on_measured(self, msg: JointState) -> None:
        positions = self._valid_positions(msg, 'joint feedback')
        if positions is not None:
            self._measured.update(positions)

    def _on_estop(self, msg: Bool) -> None:
        self._estop = msg.data

    def _on_teleop(self, msg: Bool) -> None:
        self._teleop = msg.data != self._teleop_invert

    def _on_selected(self, msg: Bool) -> None:
        self._selected = msg.data

    def _on_timer(self) -> None:
        now = time.monotonic()
        # The silence checks always run, so an input that went quiet while MoveIt was in control
        # is already known to be lost the moment teleop starts.
        leader_lost = self._leader.tick(now) and self._teleop and self._selected
        if lost_changed := leader_lost != self._lost_published:
            self._lost_published = leader_lost
            if leader_lost:
                self.get_logger().warning('Leader joint states stopped - returning to rest.')
            else:
                self.get_logger().info('Leader is publishing again - following it.')
        ext_in_use = self._teleop and not self._selected
        ext_stale = self._ext.tick(now) and ext_in_use and self._ext_mode != 'none'
        if ext_stale != self._ext_stale:
            self._ext_stale = ext_stale
            self._on_ext_stale_change(ext_stale)

        fallback = leader_lost or self._ext_stale
        if fallback != self._fallback_published or lost_changed:
            self._fallback_published = fallback
            self._fallback_pub.publish(Bool(data=fallback))

        rest = JointState()
        rest.header.stamp = self.get_clock().now().to_msg()
        if self._ext_stale and not leader_lost:
            pose = fallback_pose(
                self._ext_mode,
                self._rest,
                self._measured,
                self._held,
                self._measured.get(GRIPPER_JOINT),
            )
        else:
            pose = fallback_pose('rest', self._rest, {}, {}, self._gripper)
        rest.name = list(pose)
        rest.position = list(pose.values())
        self._rest_pub.publish(rest)
        self._publish_status(leader_lost)

    def _on_ext_stale_change(self, stale: bool) -> None:
        topic = self.get_parameter('ext_topic').value
        if not stale:
            self._held = {}
            self.get_logger().info(f'{topic} stale guard is inactive.')
            return
        self.get_logger().warning(f'{topic} stopped - ext_on_stale={self._ext_mode}.')
        if self._ext_mode == 'hold':
            self._held = {n: p for n, p in self._measured.items() if n != GRIPPER_JOINT}
            if not self._held:
                self.get_logger().error('Cannot capture a hold pose: no measured arm joints.')

    def _publish_status(self, leader_lost: bool) -> None:
        use_leader = self._selected
        selected = 'leader' if use_leader else 'ext'
        stale = leader_lost if use_leader else self._ext_stale
        on_stale = 'rest' if use_leader else self._ext_mode
        level, message = guard_summary(self._teleop, selected, stale, self._estop, on_stale)
        status = DiagnosticStatus(
            level=bytes([level]),
            name=f'{self.get_name()}: teleop',
            message=message,
            hardware_id=str(self.get_parameter('hardware_id').value),
        )
        status.values = [
            KeyValue(key='teleop', value=str(self._teleop).lower()),
            KeyValue(key='source', value=selected),
            KeyValue(key='stale', value=str(stale).lower()),
            KeyValue(key='on_stale', value=on_stale),
            KeyValue(key='emergency_stop', value=str(self._estop).lower()),
        ]
        diagnostics = DiagnosticArray(status=[status])
        diagnostics.header.stamp = self.get_clock().now().to_msg()
        self._status_pub.publish(diagnostics)


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(LeaderWatchdogNode())


if __name__ == '__main__':
    main()
