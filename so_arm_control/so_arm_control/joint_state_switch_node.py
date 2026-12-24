#!/usr/bin/env python3
"""
Speed-limited JointState switch of the follower: forwards `leader`, `ext` or `rest`.

`rest` (the leader watchdog's fallback) outranks the others while its status topic is true; the
SetBool service `use_leader` picks `leader` or `ext`. Output steps toward the input at the
per-joint velocity limits from /robot_description, which smooths every handover.
"""

import functools
import math
import xml.etree.ElementTree as ElementTree

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.utilities import joint_positions, parse_joint_velocity_and_limits
from so_arm_control.utilities.ros import (
    enable_service_events,
    LATCHED_BOOL_QOS,
    REALTIME_QOS,
    require_parameter,
    ROBOT_DESCRIPTION_QOS,
    spin_and_shutdown,
)
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

INPUTS = ('rest', 'leader', 'ext')


def velocity_clamped_step(
    current: dict[str, float],
    target: dict[str, float],
    max_velocity: dict[str, float],
    default_velocity: float,
    dt: float,
) -> dict[str, float]:
    """
    Step each of target's joints from current toward target, capped at max_velocity*dt.

    A joint missing from `current` (never seen before) bootstraps directly to its target value
    instead of ramping - there's nothing to ramp from yet. max_velocity falls back to
    default_velocity per-joint when a joint has no known URDF limit. Only target's own joints
    appear in the result - stale joints in `current` are dropped for free.
    """
    result = {}
    for name, goal in target.items():
        start = current.get(name)
        if start is None:
            result[name] = goal
            continue
        max_step = max_velocity.get(name, default_velocity) * dt
        delta = goal - start
        if abs(delta) <= max_step:
            result[name] = goal
        else:
            result[name] = start + max_step if delta > 0 else start - max_step
    return result


class JointStateSwitchNode(Node):
    """Forwards `rest` while the fallback is active, else the leader or `ext`, speed-limited."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('joint_state_switch_node', parameter_overrides=parameter_overrides)

        self.declare_parameter('output_topic', Parameter.Type.STRING)
        topic_output = require_parameter(self, 'output_topic')

        self.declare_parameter('active_input_topic', 'active_joint_input')
        self._active_pub = self.create_publisher(
            String, self.get_parameter('active_input_topic').value, LATCHED_BOOL_QOS
        )

        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('default_velocity', 2.0)  # rad/s, used until URDF limits arrive
        self.declare_parameter('robot_description_topic', 'robot_description')
        publish_rate = float(self.get_parameter('publish_rate').value)
        self._default_velocity = float(self.get_parameter('default_velocity').value)
        self._max_velocity: dict[str, float] = {}  # rad/s/joint, filled in from /robot_description

        # Published by bool_toggle_node's emergency_stop toggle. Empty = disabled (no e-stop
        # awareness); set per-namespace.
        self.declare_parameter('estop_status_topic', '')
        estop_status_topic = self.get_parameter('estop_status_topic').value
        self._estop_active = False
        if estop_status_topic:
            self.create_subscription(
                Bool,
                estop_status_topic,
                lambda msg: self._on_estop_change(msg.data),
                LATCHED_BOOL_QOS,
            )

        # Measured joint states: when set, an input that takes over starts its ramp from the
        # arm's real pose instead of the last value this node published (which may be stale,
        # or missing altogether if nothing has been forwarded yet).
        self.declare_parameter('joint_states_topic', '')
        self._measured: dict[str, float] = {}
        joint_states_topic = self.get_parameter('joint_states_topic').value
        if joint_states_topic:
            self.create_subscription(
                JointState, joint_states_topic, self._on_measured, REALTIME_QOS
            )

        # A latched Bool that turns the whole node on and off. While the node is off nothing is
        # published; when it turns on the ramp starts from the arm's measured pose. With
        # `enabled_invert` the Bool means "off" (follower.launch.py: `moveit_active`, true while
        # MoveIt is in control). '' = always on.
        self.declare_parameter('enabled_topic', '')
        self.declare_parameter('enabled_invert', False)
        enabled_topic = self.get_parameter('enabled_topic').value
        self._enabled_invert = bool(self.get_parameter('enabled_invert').value)
        self._enabled = not enabled_topic
        if enabled_topic:
            self.create_subscription(Bool, enabled_topic, self._on_enabled, LATCHED_BOOL_QOS)

        self._pub = self.create_publisher(JointState, topic_output, 10)
        self._last_output: dict[str, float] | None = None  # last position actually published

        # The three inputs. `latest` is kept up to date whether or not the input is forwarded, so
        # there is a ramp target the moment it takes over.
        self.declare_parameter('leader.topic', Parameter.Type.STRING)
        self.declare_parameter('ext.topic', Parameter.Type.STRING)
        self.declare_parameter('rest.topic', 'leader_rest_pose')
        self.declare_parameter('rest.status_topic', 'fallback_active')  # latched Bool
        self._inputs = {}
        for name in INPUTS:
            # rad/s cap on every joint while this input is forwarded (0 = only the joint limits).
            self.declare_parameter(f'{name}.max_velocity', 0.0)
            self._inputs[name] = {
                'latest': None,
                'max_velocity': float(self.get_parameter(f'{name}.max_velocity').value),
            }
            self.create_subscription(
                JointState,
                require_parameter(self, f'{name}.topic'),
                functools.partial(self._handle, name=name),
                10,
            )
        # Parallel gripper only: the leader's claw and the follower's pinion run over different
        # ranges, both read from their own URDFs. `leader.gripper_remap` rescales the leader's
        # gripper from its range onto the follower's (open = lower limit, closed = upper limit).
        self.declare_parameter('leader.gripper_remap', False)
        self.declare_parameter('leader.gripper_joint', 'gripper_joint')
        self.declare_parameter('leader.robot_description_topic', '/leader/robot_description')
        self._remap_gripper = bool(self.get_parameter('leader.gripper_remap').value)
        self._gripper_joint = str(self.get_parameter('leader.gripper_joint').value)
        self._leader_limits: dict[str, tuple[float, float]] = {}
        if self._remap_gripper:
            self.create_subscription(
                String,
                self.get_parameter('leader.robot_description_topic').value,
                self._on_leader_description,
                ROBOT_DESCRIPTION_QOS,
            )
        self._limits: dict[str, tuple[float, float]] = {}
        self._rest_active = False
        self.create_subscription(
            Bool,
            self.get_parameter('rest.status_topic').value,
            self._on_rest_status,
            LATCHED_BOOL_QOS,
        )

        # `use_leader`: leader (true) or ext (false).
        self.declare_parameter('initial_use_leader', True)
        self._use_leader = bool(self.get_parameter('initial_use_leader').value)
        enable_service_events(
            self.create_service(SetBool, 'use_leader', self._on_use_leader), self
        )
        self._use_leader_pub = self.create_publisher(Bool, 'use_leader_active', LATCHED_BOOL_QOS)
        self._use_leader_pub.publish(Bool(data=self._use_leader))

        self.create_subscription(
            String,
            self.get_parameter('robot_description_topic').value,
            self._on_robot_description,
            ROBOT_DESCRIPTION_QOS,
        )
        self._active_pub.publish(String(data=self._reported_input()))
        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)

        self.get_logger().info(
            f'joint_state_switch_node ready: forwarding {self._active_input_name()!r} '
            f'(use_leader={self._use_leader}) to {topic_output}'
        )

    def _on_robot_description(self, msg: String) -> None:
        """Load joint velocity limits using the bridge's sources and precedence."""
        try:
            # joint_names=None: unlike joint_trajectory_bridge, this node doesn't know its own
            # joint set up front (inputs are forwarded verbatim, whatever names they carry).
            max_velocity, limits = parse_joint_velocity_and_limits(msg.data, joint_names=None)
        except ElementTree.ParseError as exc:
            self.get_logger().error(f'Failed to parse robot_description as XML: {exc}')
            return

        self._max_velocity = max_velocity
        self._limits = limits
        self.get_logger().info(f'Loaded per-joint velocity limits from URDF: {max_velocity}')

    def _active_input_name(self) -> str:
        """Return `rest` while the fallback is active, else the leader or ext."""
        if self._rest_active:
            return 'rest'
        return 'leader' if self._use_leader else 'ext'

    def _reported_input(self) -> str:
        """Return the forwarded input for `active_input_topic`, or `none` while the node is off."""
        return self._active_input_name() if self._enabled else 'none'

    def _publish_selection(self, was_active: str) -> None:
        """Ramp from the real pose after a change of the forwarded input, and report it."""
        now_active = self._active_input_name()
        if self._measured and now_active != was_active:
            # A different input takes over: ramp from where the arm really is.
            self._last_output = dict(self._measured)
        self._active_pub.publish(String(data=self._reported_input()))

    def _on_rest_status(self, msg: Bool) -> None:
        was_active = self._active_input_name()
        self._rest_active = msg.data
        self.get_logger().info(
            f"'rest' -> {'active' if msg.data else 'inactive'} "
            f'(now forwarding {self._active_input_name()!r})'
        )
        self._publish_selection(was_active)

    def _on_enabled(self, msg: Bool) -> None:
        enabled = msg.data != self._enabled_invert
        if enabled and not self._enabled:
            self._last_output = dict(self._measured) if self._measured else None
        changed = enabled != self._enabled
        self._enabled = enabled
        if changed:
            self._active_pub.publish(String(data=self._reported_input()))

    def _on_measured(self, msg: JointState) -> None:
        try:
            self._measured.update(joint_positions(msg))
        except ValueError:
            pass

    def _handle(self, msg: JointState, *, name: str) -> None:
        """
        Record msg as the latest sample from `name`, regardless of whether it is forwarded.

        Kept up to date even while another input is forwarded so there's an immediate ramp
        target the moment this input is chosen - no stalling on the first tick after a switch.
        """
        try:
            positions = joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid {name} joint command: {exc}', throttle_duration_sec=5.0
            )
            return
        if name == 'leader' and self._remap_gripper and self._gripper_joint in positions:
            positions = self._remapped_leader_gripper(positions)
        self._inputs[name]['latest'] = positions

    def _on_leader_description(self, msg: String) -> None:
        """Learn the leader's joint ranges from its own robot_description."""
        try:
            _velocity, limits = parse_joint_velocity_and_limits(msg.data, joint_names=None)
        except ElementTree.ParseError as exc:
            self.get_logger().error(f'Failed to parse the leader robot_description: {exc}')
            return
        self._leader_limits = limits
        self.get_logger().info(
            f'Leader {self._gripper_joint} range from its URDF: {limits.get(self._gripper_joint)}'
        )

    def _remapped_leader_gripper(self, positions: dict) -> dict:
        """Rescale the leader's gripper range onto the follower's (open to closed)."""
        positions = dict(positions)
        leader = self._leader_limits.get(self._gripper_joint)
        follower = self._limits.get(self._gripper_joint)
        if (
            leader is None
            or follower is None
            or not all(math.isfinite(value) for value in (*leader, *follower))
            or leader[1] <= leader[0]
            or follower[1] <= follower[0]
        ):
            self.get_logger().warning(
                'Holding leader gripper: valid leader and follower ranges are not available',
                throttle_duration_sec=5.0,
            )
            del positions[self._gripper_joint]
            return positions
        fraction = (positions[self._gripper_joint] - leader[0]) / (leader[1] - leader[0])
        fraction = min(max(fraction, 0.0), 1.0)
        positions[self._gripper_joint] = follower[0] + fraction * (follower[1] - follower[0])
        return positions

    def _on_use_leader(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        """Choose the leader (true) or ext (false); refused while MoveIt is in control."""
        if not self._enabled:
            # A source chosen now would decide where the arm goes the moment teleop starts.
            response.success = False
            response.message = 'use_leader not changed: MoveIt is in control'
            return response
        was_active = self._active_input_name()
        self._use_leader = bool(request.data)
        self._use_leader_pub.publish(Bool(data=self._use_leader))
        self._publish_selection(was_active)
        response.success = True
        response.message = (
            f"use_leader -> {self._use_leader} (forwarding '{self._active_input_name()}')"
        )
        return response

    def _on_estop_change(self, value: bool) -> None:
        self._estop_active = value

    def _on_timer(self) -> None:
        """Step self._last_output toward the forwarded input's latest sample, velocity-limited."""
        if self._estop_active or not self._enabled:
            # Freeze in place during e-stop instead of chasing the input; and publish
            # nothing while something else (MoveIt) is in control.
            return
        active = self._inputs[self._active_input_name()]
        target = active['latest']
        if target is None:
            return  # nothing published on the forwarded input yet: the arm holds

        if (
            self._remap_gripper
            and self._active_input_name() == 'leader'
            and self._gripper_joint in target
            and (self._last_output is None or self._gripper_joint not in self._last_output)
        ):
            measured = self._measured.get(self._gripper_joint)
            if measured is None:
                self.get_logger().warning(
                    'Holding leader gripper until its measured position is available',
                    throttle_duration_sec=5.0,
                )
                target = {
                    name: value for name, value in target.items() if name != self._gripper_joint
                }
                if not target:
                    return
            else:
                if self._last_output is None:
                    self._last_output = dict(target)
                self._last_output[self._gripper_joint] = measured

        if self._last_output is None:
            self._last_output = dict(target)
        else:
            dt = self._timer.timer_period_ns * 1e-9
            max_velocity, default_velocity = self._max_velocity, self._default_velocity
            cap = active['max_velocity']
            if cap > 0.0:
                max_velocity = {
                    joint: min(max_velocity.get(joint, default_velocity), cap) for joint in target
                }
                default_velocity = min(default_velocity, cap)
            # velocity_clamped_step's output only has target's keys, so joints no longer
            # present in the forwarded input's own message shape are dropped for free.
            self._last_output = velocity_clamped_step(
                self._last_output,
                target,
                max_velocity,
                default_velocity,
                dt,
            )

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(self._last_output.keys())
        out.position = list(self._last_output.values())
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JointStateSwitchNode()
    spin_and_shutdown(node)


if __name__ == '__main__':
    main()
