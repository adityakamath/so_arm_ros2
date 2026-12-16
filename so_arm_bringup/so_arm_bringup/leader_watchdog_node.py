#!/usr/bin/env python3
"""
Guard the tracking input: act when the leader, or your own node, stops publishing.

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

Your own node's `joint_commands_ext` is guarded too, while it is the selected source (no leader
arm, or `use_leader` off). When it goes silent for `ext_timeout` seconds, `ext_on_stale` decides:

- `hold` (default): the arm stays at the pose it measured at that moment;
- `rest`: the arm goes to the rest pose, the gripper where it is;
- `estop`: /emergency_stop is called and never released here;
- `none`: nothing.

For `hold` and `rest` the same `leader_rest_pose` topic and latched `fallback_active` Bool drive
the switch's `rest` input; `ext` is followed again after `ext_resume_after` seconds of steady
messages. `tracking_status` (DiagnosticStatus) reports what the guard sees.

A leader that is still publishing frozen values (the driver keeps the last state while it retries a
broken serial link) looks alive here until the driver gives up and stops publishing.
"""

import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import JointState
from so_arm_control.utilities import joint_positions
from so_arm_control.utilities.ros import (
    LATCHED_BOOL_QOS,
    REALTIME_QOS,
    require_parameter,
    spin_and_shutdown,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
import yaml

GRIPPER_JOINT = 'gripper_joint'
ON_STALE = ('hold', 'rest', 'estop', 'none')
LEADER_JOINT_STATES = '/leader/joint_states'
BRIDGE_STATUS_TIMEOUT = 1.0
ESTOP_RESPONSE_TIMEOUT = 5.0
ESTOP_DISCOVERY_RETRY = 1.0
BRIDGE_STATUS_FIELDS = ('limit_clamped', 'collision_adjusted', 'collision_rejected')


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
    Return the pose the switch's `rest` input publishes while the tracking input is lost.

    `hold` repeats the pose captured when the input went silent (`held`, else what is measured
    now); anything else is the rest pose. The gripper is never moved: it keeps `gripper`, in case
    it holds something.
    """
    pose = dict(held or measured) if mode == 'hold' else dict(rest)
    if gripper is not None:
        pose[GRIPPER_JOINT] = gripper
    return pose


def guard_summary(tracking: bool, selected: str, stale: bool, estop: bool, on_stale: str) -> tuple:
    """Return (level, message) for `tracking_status`: 0 OK, 1 WARN, 2 ERROR."""
    if estop:
        return 2, 'e-stop active'
    if not tracking:
        return 0, 'MoveIt is in control'
    if stale:
        return 1, f'{selected} input stale ({on_stale})'
    return 0, f'tracking {selected}'


class LeaderWatchdogNode(Node):
    """Publish `leader_lost`, `fallback_active` and the pose the switch falls back to."""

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
        # false when there is no leader arm: only the ext guard runs.
        self.declare_parameter('leader_enabled', True)
        self.declare_parameter('fallback_topic', 'fallback_active')  # latched: rest input active
        self.declare_parameter('status_topic', 'tracking_status')
        # Your own node's input.
        self.declare_parameter('ext_topic', 'joint_commands_ext')
        self.declare_parameter('ext_on_stale', 'hold')  # hold, rest, estop or none
        self.declare_parameter('ext_timeout', 1.0)
        self.declare_parameter('ext_resume_after', 2.0)
        self.declare_parameter('measured_topic', 'joint_states')
        self.declare_parameter('estop_service', 'emergency_stop')
        self.declare_parameter('estop_status_topic', 'emergency_stop_active')
        self.declare_parameter('bridge_status_topic', 'bridge_adjustment_status')
        control_share = get_package_share_directory('so_arm_control')
        with open(f'{control_share}/config/joint_trajectory_bridge.yaml') as stream:
            bridge = yaml.safe_load(stream)['/**/joint_trajectory_bridge']
            bridge_params = bridge['ros__parameters']
        self.declare_parameter('joint_names', bridge_params['joint_names'])

        timeout = float(self.get_parameter('timeout').value)
        self._watchdog = LeaderWatchdog(timeout, float(self.get_parameter('resume_after').value))
        share = get_package_share_directory('so_arm_description')
        with open(f'{share}/config/urdf_config.yaml') as stream:
            self._rest = rest_positions(
                yaml.safe_load(stream), require_parameter(self, 'joint_names', array=True)
            )
        self._gripper = None  # the last gripper position the leader sent
        self._leader_enabled = bool(self.get_parameter('leader_enabled').value)
        self._ext_mode = str(self.get_parameter('ext_on_stale').value)
        if self._ext_mode not in ON_STALE:
            raise ValueError(f'ext_on_stale must be one of {ON_STALE}, got {self._ext_mode!r}')
        self._ext = LeaderWatchdog(
            float(self.get_parameter('ext_timeout').value),
            float(self.get_parameter('ext_resume_after').value),
        )
        self._measured = {}
        self._held = {}
        self._ext_stale = False
        self._estop = False
        self._estop_request = 'not_requested'
        self._estop_error = ''
        self._estop_request_started = 0.0
        self._estop_next_discovery = 0.0
        self._estop_episode_handled = False
        self._estop_inflight = None
        self._bridge_status = {}
        self._bridge_status_time = None
        self._estop_client = self.create_client(SetBool, self.get_parameter('estop_service').value)
        self.create_subscription(
            JointState, self.get_parameter('ext_topic').value, self._on_ext, 10
        )
        self.create_subscription(
            JointState, self.get_parameter('measured_topic').value, self._on_measured, 10
        )
        self.create_subscription(
            Bool,
            self.get_parameter('estop_status_topic').value,
            self._on_estop,
            LATCHED_BOOL_QOS,
        )
        self.create_subscription(
            DiagnosticStatus,
            self.get_parameter('bridge_status_topic').value,
            self._on_bridge_status,
            REALTIME_QOS,
        )
        self._fallback_pub = self.create_publisher(
            Bool, self.get_parameter('fallback_topic').value, LATCHED_BOOL_QOS
        )
        self._fallback_pub.publish(Bool(data=False))
        self._fallback_published = False
        self._status_pub = self.create_publisher(
            DiagnosticStatus, self.get_parameter('status_topic').value, 10
        )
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
        self.create_timer(
            1.0 / float(self.get_parameter('rate').value),
            self._on_timer,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self.get_logger().info(
            f'Watching {self.get_parameter("leader_topic").value}: after {timeout:g} s of silence '
            f'the follower returns to rest {self._rest}'
        )

    def _on_leader(self, msg: JointState) -> None:
        try:
            positions = joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid leader joint state: {exc}', throttle_duration_sec=5.0
            )
            return
        if GRIPPER_JOINT in positions:
            self._gripper = positions[GRIPPER_JOINT]
        self._watchdog.on_message(time.monotonic())

    def _on_ext(self, msg: JointState) -> None:
        try:
            joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid external joint command: {exc}', throttle_duration_sec=5.0
            )
            return
        self._ext.on_message(time.monotonic())

    def _on_measured(self, msg: JointState) -> None:
        try:
            self._measured.update(joint_positions(msg))
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid joint feedback: {exc}', throttle_duration_sec=5.0
            )

    def _on_estop(self, msg: Bool) -> None:
        self._estop = msg.data
        if msg.data and (self._ext.lost or self._ext_stale):
            self._estop_episode_handled = True

    def _on_bridge_status(self, msg: DiagnosticStatus) -> None:
        values = {item.key: item.value for item in msg.values}
        if any(
            values.get(key) not in ('true', 'false', 'unknown') for key in BRIDGE_STATUS_FIELDS
        ):
            self._bridge_status = {}
            self._bridge_status_time = None
            self.get_logger().warning(
                'Invalid bridge adjustment status.', throttle_duration_sec=5.0
            )
            return
        self._bridge_status = {key: values[key] for key in BRIDGE_STATUS_FIELDS}
        self._bridge_status_time = time.monotonic()

    def _on_tracking(self, msg: Bool) -> None:
        self._tracking = msg.data

    def _on_selected(self, msg: Bool) -> None:
        self._selected = msg.data

    def _on_timer(self) -> None:
        if (
            self._estop_request == 'pending'
            and time.monotonic() - self._estop_request_started > ESTOP_RESPONSE_TIMEOUT
        ):
            self._estop_failed('E-stop response timed out; activation is unconfirmed.')
        # The silence checks always run, so an input that went quiet while MoveIt was in control
        # is already known to be lost the moment tracking starts.
        leader_lost = (
            self._leader_enabled
            and self._watchdog.tick(time.monotonic())
            and self._tracking
            and self._selected
        )
        if lost_changed := leader_lost != self._lost_published:
            self._lost_published = leader_lost
            self._lost_pub.publish(Bool(data=leader_lost))
            if leader_lost:
                self.get_logger().warning('Leader joint states stopped - returning to rest.')
            else:
                self.get_logger().info('Leader is publishing again - following it.')
        ext_in_use = self._tracking and not (self._leader_enabled and self._selected)
        ext_lost = self._ext.tick(time.monotonic())
        if not ext_lost:
            self._estop_episode_handled = False
            self._estop_next_discovery = 0.0
        ext_stale = ext_lost and ext_in_use and self._ext_mode != 'none'
        if ext_stale != self._ext_stale:
            self._ext_stale = ext_stale
            self._on_ext_stale_change(ext_stale)
        if ext_stale and self._ext_mode == 'estop':
            self._maybe_request_estop()

        ext_fallback = self._ext_stale and self._ext_mode in ('hold', 'rest')
        fallback = leader_lost or ext_fallback
        if fallback != self._fallback_published or lost_changed:
            self._fallback_published = fallback
            self._fallback_pub.publish(Bool(data=fallback))

        rest = JointState()
        rest.header.stamp = self.get_clock().now().to_msg()
        if ext_fallback and not leader_lost:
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
        elif self._ext_mode == 'estop':
            self._maybe_request_estop()

    def _maybe_request_estop(self) -> None:
        if self._estop_episode_handled:
            return
        if self._estop or self._estop_inflight is not None:
            self._estop_episode_handled = True
            return
        now = time.monotonic()
        if now < self._estop_next_discovery:
            return
        if not self._estop_client.service_is_ready():
            self._estop_next_discovery = now + ESTOP_DISCOVERY_RETRY
            self._estop_failed('The e-stop service is not available.')
            return

        # A sent request can still be processed after a timeout or manual release.
        self._estop_episode_handled = True
        try:
            future = self._estop_client.call_async(SetBool.Request(data=True))
        except RuntimeError as exc:
            self._estop_failed(f'E-stop request could not be sent: {exc}')
            return
        self._estop_inflight = future
        self._estop_request = 'pending'
        self._estop_error = ''
        self._estop_request_started = now
        future.add_done_callback(self._on_estop_response)

    def _estop_failed(self, message: str) -> None:
        if self._estop_request != 'failed' or self._estop_error != message:
            self.get_logger().error(message)
        self._estop_request = 'failed'
        self._estop_error = message

    def _on_estop_response(self, future) -> None:
        error = None if future.cancelled() else future.exception()
        if future is not self._estop_inflight:
            return
        self._estop_inflight = None
        if future.cancelled():
            self._estop_failed('E-stop request was cancelled; activation is unconfirmed.')
        elif error is not None:
            self._estop_failed(f'E-stop request failed: {error}')
        else:
            response = future.result()
            if response is None:
                self._estop_failed('E-stop response was empty; activation is unconfirmed.')
            elif not response.success:
                self._estop_failed(f'E-stop request rejected: {response.message}')
            else:
                self._estop_request = 'accepted'
                self._estop_error = ''

    def _publish_status(self, leader_lost: bool) -> None:
        use_leader = self._leader_enabled and self._selected
        selected = 'leader' if use_leader else 'ext'
        stale = leader_lost if use_leader else self._ext_stale
        level, message = guard_summary(
            self._tracking, selected, stale, self._estop, 'rest' if use_leader else self._ext_mode
        )
        if self._estop_request == 'failed' and not self._estop:
            level, message = 2, 'e-stop request failed'
        status = DiagnosticStatus(
            level=bytes([level]), name='tracking_status', message=message
        )
        status.values = [
            KeyValue(key='tracking', value=str(self._tracking).lower()),
            KeyValue(key='source', value=selected),
            KeyValue(key='stale', value=str(stale).lower()),
            KeyValue(key='on_stale', value='rest' if use_leader else self._ext_mode),
            KeyValue(key='emergency_stop', value=str(self._estop).lower()),
            KeyValue(key='estop_request', value=self._estop_request),
            KeyValue(key='estop_error', value=self._estop_error),
        ]
        bridge_fresh = (
            self._bridge_status_time is not None
            and time.monotonic() - self._bridge_status_time <= BRIDGE_STATUS_TIMEOUT
        )
        status.values.extend([
            KeyValue(key=key, value=self._bridge_status[key] if bridge_fresh else 'unknown')
            for key in BRIDGE_STATUS_FIELDS
        ])
        self._status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(LeaderWatchdogNode())


if __name__ == '__main__':
    main()
