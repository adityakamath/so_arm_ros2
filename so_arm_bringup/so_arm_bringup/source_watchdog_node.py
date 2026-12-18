#!/usr/bin/env python3
"""
Guard the source that writes to the arm: act when it stops publishing.

follower.launch.py starts this next to the joint_state_switch_node that feeds the bridge. The
switch chooses one of four sources (`leader`, `ext`, `joystick`, `debug`) and reports the choice on
the latched `teleop_source` topic. This node watches all four topics and publishes:

- `fallback_active` (latched Bool): true while the chosen source is lost and its `on_stale` is
  not `none`. It is the status topic of the switch's `rest` input, so while it is true the switch
  forwards `leader_rest_pose` instead of the source (still through the bridge's limits and
  self-collision check);
- `leader_rest_pose` (JointState, `rate` Hz): the pose to fall back to.

A source is lost once it has been silent for `timeout` seconds. It is followed again once it has
published steadily for `resume_after` seconds, so a flapping link doesn't make the arm jump
between the fallback pose and the source. A source that has never published is not lost: the
switch has nothing to forward, so the arm holds where it is.

`<source>_on_stale` decides what the arm does when its chosen source is lost:

- `hold` keeps the pose measured when the source went silent;
- `rest` goes to the rest pose;
- `none` does nothing (the switch keeps the last value it ramped to).

The gripper is left where it is: at the last position the leader sent, for the leader, else at the
measured one.

The guard reports what it sees as a DiagnosticArray on `/diagnostics`, for diagnostic_aggregator.
To stop the arm when a source dies, call /emergency_stop from that node.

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
from std_msgs.msg import Bool, String

GRIPPER_JOINT = 'gripper_joint'
ON_STALE = ('hold', 'rest', 'none')
SOURCES = ('leader', 'ext', 'joystick', 'debug')  # the inputs of joint_state_switch_node
SOURCE_TOPICS = {
    'leader': '/leader/joint_states',
    'ext': 'joint_commands_ext',
    'joystick': 'joint_commands_joystick',
    'debug': 'joint_commands_debug',
}
SOURCE_ON_STALE = {'leader': 'rest', 'ext': 'hold', 'joystick': 'hold', 'debug': 'none'}


class InputGuard:
    """Decide from message times whether an input is lost; no ROS, so it is unit-testable."""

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
        """Update and return whether the input is lost."""
        if self._last is None:
            return False  # never seen: nothing to follow, so the arm holds
        silent = now - self._last > self._timeout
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
    Return the pose the switch's `rest` input publishes while the chosen source is lost.

    `hold` repeats the pose captured when the source went silent (`held`, else what is measured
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


class SourceWatchdogNode(Node):
    """Publish `fallback_active` and the pose the switch falls back to."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('source_watchdog_node', parameter_overrides=parameter_overrides)
        for source in SOURCES:
            self.declare_parameter(f'{source}_topic', SOURCE_TOPICS[source])
            self.declare_parameter(f'{source}_on_stale', SOURCE_ON_STALE[source])
        self.declare_parameter('timeout', 1.0)  # s of silence before a source counts as lost
        self.declare_parameter('resume_after', 2.0)  # s of steady messages before following again
        self.declare_parameter('rest_topic', 'leader_rest_pose')
        self.declare_parameter('rate', 10.0)  # Hz, rest pose and silence check
        # teleop_manager_node's latched `teleop_active`: a source only counts as lost while
        # the arm is in teleop mode (an idle leader may be off or unplugged). '' = always.
        self.declare_parameter('teleop_topic', 'teleop_active')
        # joint_state_switch_node's latched `teleop_source`: only the chosen source is guarded.
        self.declare_parameter('source_topic', 'teleop_source')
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
        self._source_guards = {source: InputGuard(timeout, resume_after) for source in SOURCES}
        self._modes = {}
        for source in SOURCES:
            mode = str(self.get_parameter(f'{source}_on_stale').value)
            if mode not in ON_STALE:
                raise ValueError(f'{source}_on_stale must be one of {ON_STALE}, got {mode!r}')
            self._modes[source] = mode
        share = get_package_share_directory('so_arm_description')
        self._rest = rest_positions(
            load_urdf_config(
                f'{share}/config/urdf_config.yaml', str(self.get_parameter('model').value)
            ),
            require_parameter(self, 'joint_names', array=True),
        )
        self._gripper = None  # the last gripper position the leader sent
        self._source = 'leader'  # until joint_state_switch_node reports the choice
        self._measured = {}
        self._held = {}
        self._stale = False  # the chosen source is lost and its mode is not `none`
        self._stale_source = None  # the source that `_stale` and `_held` belong to
        self._estop = False
        self._fallback_published = False

        teleop_topic = self.get_parameter('teleop_topic').value
        self._teleop = not teleop_topic
        if teleop_topic:
            self.create_subscription(Bool, teleop_topic, self._on_teleop, LATCHED_BOOL_QOS)
        self.create_subscription(
            String, self.get_parameter('source_topic').value, self._on_source, LATCHED_BOOL_QOS
        )
        for source in SOURCES:
            self.create_subscription(
                JointState,
                self.get_parameter(f'{source}_topic').value,
                lambda msg, source=source: self._on_source_message(source, msg),
                10,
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
            f'Guarding the chosen source ({self._modes}): after {timeout:g} s of silence '
            f'the follower holds or goes to rest {self._rest}'
        )

    def _valid_positions(self, msg: JointState, what: str) -> dict | None:
        try:
            return joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid {what}: {exc}', throttle_duration_sec=5.0
            )
            return None

    def _on_source_message(self, source: str, msg: JointState) -> None:
        positions = self._valid_positions(msg, f'{source} joint command')
        if positions is None:
            return
        if source == 'leader' and GRIPPER_JOINT in positions:
            self._gripper = positions[GRIPPER_JOINT]
        self._source_guards[source].on_message(time.monotonic())

    def _on_leader(self, msg: JointState) -> None:
        self._on_source_message('leader', msg)

    def _on_ext(self, msg: JointState) -> None:
        self._on_source_message('ext', msg)

    def _on_measured(self, msg: JointState) -> None:
        positions = self._valid_positions(msg, 'joint feedback')
        if positions is not None:
            self._measured.update(positions)

    def _on_estop(self, msg: Bool) -> None:
        self._estop = msg.data

    def _on_teleop(self, msg: Bool) -> None:
        self._teleop = msg.data

    def _on_source(self, msg: String) -> None:
        if msg.data in SOURCES:
            self._source = msg.data

    def _on_timer(self) -> None:
        now = time.monotonic()
        # Every silence check runs, so a source that went quiet while MoveIt was in control (or
        # while another source was chosen) is already known to be lost when it is chosen.
        lost = {source: guard.tick(now) for source, guard in self._source_guards.items()}
        source = self._source
        mode = self._modes[source]
        stale = lost[source] and self._teleop and mode != 'none'
        if (stale, source if stale else None) != (self._stale, self._stale_source):
            self._stale, self._stale_source = stale, (source if stale else None)
            self._on_stale_change(source, stale)

        fallback = self._stale
        if fallback != self._fallback_published:
            self._fallback_published = fallback
            self._fallback_pub.publish(Bool(data=fallback))

        rest = JointState()
        rest.header.stamp = self.get_clock().now().to_msg()
        gripper = self._gripper if source == 'leader' else self._measured.get(GRIPPER_JOINT)
        pose = fallback_pose(
            mode if self._stale else 'rest', self._rest, self._measured, self._held, gripper
        )
        rest.name = list(pose)
        rest.position = list(pose.values())
        self._rest_pub.publish(rest)
        self._publish_status(source, lost[source] and mode != 'none')

    def _on_stale_change(self, source: str, stale: bool) -> None:
        topic = self.get_parameter(f'{source}_topic').value
        if not stale:
            self._held = {}
            self.get_logger().info(f'{topic} stale guard is inactive.')
            return
        mode = self._modes[source]
        self.get_logger().warning(f'{topic} stopped - {source}_on_stale={mode}.')
        if mode == 'hold':
            self._held = {n: p for n, p in self._measured.items() if n != GRIPPER_JOINT}
            if not self._held:
                self.get_logger().error('Cannot capture a hold pose: no measured arm joints.')

    def _publish_status(self, source: str, stale: bool) -> None:
        on_stale = self._modes[source]
        level, message = guard_summary(self._teleop, source, stale, self._estop, on_stale)
        status = DiagnosticStatus(
            level=bytes([level]),
            name=f'{self.get_name()}: teleop',
            message=message,
            hardware_id=str(self.get_parameter('hardware_id').value),
        )
        status.values = [
            KeyValue(key='teleop', value=str(self._teleop).lower()),
            KeyValue(key='source', value=source),
            KeyValue(key='stale', value=str(stale).lower()),
            KeyValue(key='on_stale', value=on_stale),
            KeyValue(key='emergency_stop', value=str(self._estop).lower()),
        ]
        diagnostics = DiagnosticArray(status=[status])
        diagnostics.header.stamp = self.get_clock().now().to_msg()
        self._status_pub.publish(diagnostics)


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(SourceWatchdogNode())


if __name__ == '__main__':
    main()
