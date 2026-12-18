#!/usr/bin/env python3
"""
JointState switch: forwards the one input the three source switches select, speed-limited.

Four inputs can publish at once (`ext` for an autonomous node, `debug` for GUI sliders, `leader`
for a leader arm, `joystick` for the joystick IK). Three SetBool services choose which one writes
to the arm, as a tree:

  autonomous true                 -> ext
  autonomous false (a person drives):
    debug true                    -> debug
    debug false, use_leader true  -> leader
    debug false, use_leader false -> joystick

The three values are remembered whatever the arm is doing (MoveIt in control, say), so a switch
call never fails; they take effect once teleop is on. An input with a `status_topic` (the
watchdog's `rest` input) outranks the tree while its latched Bool is true. If the chosen input has
not published, nothing is forwarded and the arm holds.

Output is velocity-limited (per-joint limits from /robot_description, same source as
joint_trajectory_bridge), not a raw passthrough - a timer continuously steps the last
published position toward the chosen input. This smooths every handover (a different source
takes over, and any jump the chosen input's own stream makes) with one generic mechanism,
rather than each input having to smooth its own transitions.
"""

import functools
import xml.etree.ElementTree as ElementTree

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.utilities import joint_positions, parse_joint_velocity_and_limits
from so_arm_control.utilities.ros import (
    LATCHED_BOOL_QOS,
    REALTIME_QOS,
    require_parameter,
    ROBOT_DESCRIPTION_QOS,
    spin_and_shutdown,
)
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


SWITCHES = ('autonomous', 'use_leader', 'debug')  # the SetBool services, in the tree's order


def resolve_source(autonomous: bool, use_leader: bool, debug: bool) -> str:
    """Return the name of the input that writes to the arm, from the three switches."""
    if autonomous:
        return 'ext'
    if debug:
        return 'debug'
    return 'leader' if use_leader else 'joystick'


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
    """Forwards the input that the autonomous, debug and use_leader switches select."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('joint_state_switch_node', parameter_overrides=parameter_overrides)

        self.declare_parameter('output_topic', Parameter.Type.STRING)
        topic_output = require_parameter(self, 'output_topic')

        self.declare_parameter('active_input_topic', 'active_joint_input')
        active_input_topic = self.get_parameter('active_input_topic').value
        self._active_pub = self.create_publisher(String, active_input_topic, LATCHED_BOOL_QOS)

        # The input the switches choose, without the status-topic override: what the watchdog
        # guards and the joystick IK follows.
        self.declare_parameter('source_topic', 'teleop_source')
        self._source_pub = self.create_publisher(
            String, self.get_parameter('source_topic').value, LATCHED_BOOL_QOS
        )

        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('default_velocity', 2.0)  # rad/s, used until URDF limits arrive
        self.declare_parameter('robot_description_topic', 'robot_description')
        publish_rate = float(self.get_parameter('publish_rate').value)
        self._default_velocity = float(self.get_parameter('default_velocity').value)
        self._max_velocity: dict[str, float] = {}  # rad/s/joint, filled in from /robot_description

        # Each name has '.topic' and, for an override input such as `rest`, '.status_topic'.
        # The tree picks among ext, debug, leader and joystick; an input missing here is never
        # chosen, and then nothing is forwarded.
        self.declare_parameter('inputs', [''])
        input_names = [name for name in self.get_parameter('inputs').value if name]
        if not input_names:
            raise RuntimeError(
                "Required parameter 'inputs' is empty or unset - pass it via a parameters "
                'yaml (e.g. so_arm_bringup/config/follower.yaml) or -p inputs:="[...]" on the '
                'command line.'
            )

        # Published by bool_toggle_node's emergency_stop toggle. Empty = disabled (no e-stop
        # awareness); set per-namespace (leader/follower each get their own bool_toggle_node).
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

        # A latched Bool that turns the whole node on and off (follower.launch.py:
        # `teleop_active`).
        # While it is false nothing is published; when it turns true the ramp starts from the
        # arm's measured pose. '' = always on.
        self.declare_parameter('enabled_topic', '')
        enabled_topic = self.get_parameter('enabled_topic').value
        self._enabled = not enabled_topic
        if enabled_topic:
            self.create_subscription(Bool, enabled_topic, self._on_enabled, LATCHED_BOOL_QOS)

        self._pub = self.create_publisher(JointState, topic_output, 10)
        self._last_output: dict[str, float] | None = None  # last position actually published
        self._inputs = []
        for name in input_names:
            self.declare_parameter(f'{name}.topic', Parameter.Type.STRING)
            # status_topic: a latched Bool published elsewhere (the watchdog's
            # 'fallback_active'); while it is true this input outranks the tree.
            self.declare_parameter(f'{name}.status_topic', '')
            # rad/s cap on every joint while this input is forwarded (0 = only the joint limits).
            self.declare_parameter(f'{name}.max_velocity', 0.0)
            topic = require_parameter(self, f'{name}.topic')
            status_topic = self.get_parameter(f'{name}.status_topic').value
            self._inputs.append(
                {
                    'name': name,
                    'active': False,
                    'latest': None,
                    'status_topic': status_topic,
                    'max_velocity': float(self.get_parameter(f'{name}.max_velocity').value),
                }
            )

            self.create_subscription(
                JointState,
                topic,
                functools.partial(self._handle, name=name),
                10,
            )
            if status_topic:
                self.create_subscription(
                    Bool,
                    status_topic,
                    functools.partial(self._on_status_topic, name),
                    LATCHED_BOOL_QOS,
                )

        # The three source switches: remembered whatever the arm is doing, and each reported on a
        # latched `<name>_active` topic (bool_toggle_node's Trigger wrappers follow it).
        self._switches = {}
        self._switch_pubs = {}
        for switch in SWITCHES:
            self.declare_parameter(f'initial_{switch}', switch == 'use_leader')
            self._switches[switch] = bool(self.get_parameter(f'initial_{switch}').value)
            self.create_service(SetBool, switch, functools.partial(self._on_switch, name=switch))
            self._switch_pubs[switch] = self.create_publisher(
                Bool, f'{switch}_active', LATCHED_BOOL_QOS
            )
            self._switch_pubs[switch].publish(Bool(data=self._switches[switch]))

        robot_description_topic = self.get_parameter('robot_description_topic').value
        self.create_subscription(
            String,
            robot_description_topic,
            self._on_robot_description,
            ROBOT_DESCRIPTION_QOS,
        )
        self._active_pub.publish(String(data=self._active_input_name()))
        self._source_pub.publish(String(data=self._chosen_name()))
        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)

        self.get_logger().info(
            'joint_state_switch_node ready\n'
            + '\n'.join(f"  {i['name']}: {i}" for i in self._inputs)
            + f'\n  switches: {self._switches} -> {self._chosen_name()}'
            + f'\n  output: {topic_output}'
        )

    def _on_robot_description(self, msg: String) -> None:
        """Load joint velocity limits using the bridge's sources and precedence."""
        try:
            # joint_names=None: unlike joint_trajectory_bridge, this node doesn't know its own
            # joint set up front (inputs are forwarded verbatim, whatever names they carry).
            max_velocity, _limits = parse_joint_velocity_and_limits(msg.data, joint_names=None)
        except ElementTree.ParseError as exc:
            self.get_logger().error(f'Failed to parse robot_description as XML: {exc}')
            return

        self._max_velocity = max_velocity
        self.get_logger().info(f'Loaded per-joint velocity limits from URDF: {max_velocity}')

    def _chosen_name(self) -> str:
        """Return the input the three switches choose."""
        return resolve_source(**self._switches)

    def _active_input_name(self) -> str:
        """Return the first status-topic input that is active, else the chosen input."""
        for inp in self._inputs:
            if inp['status_topic'] and inp['active']:
                return inp['name']
        return self._chosen_name()

    def _publish_selection(self, was_active: str) -> None:
        """Ramp from the real pose after a change of the forwarded input, and report both."""
        now_active = self._active_input_name()
        if self._measured and now_active != was_active:
            # A different input takes over: ramp from where the arm really is.
            self._last_output = dict(self._measured)
        self._active_pub.publish(String(data=now_active))
        self._source_pub.publish(String(data=self._chosen_name()))

    def _on_status_topic(self, name: str, msg: Bool) -> None:
        self._set_active(name, msg.data)

    def _on_enabled(self, msg: Bool) -> None:
        if msg.data and not self._enabled:
            self._last_output = dict(self._measured) if self._measured else None
        self._enabled = msg.data

    def _on_measured(self, msg: JointState) -> None:
        try:
            self._measured.update(joint_positions(msg))
        except ValueError:
            pass

    def _set_active(self, name: str, active: bool) -> None:
        was_active = self._active_input_name()
        for inp in self._inputs:
            if inp['name'] == name:
                inp['active'] = active
        self.get_logger().info(
            f"'{name}' -> {'active' if active else 'inactive'} "
            f'(now forwarding {self._active_input_name()!r})'
        )
        self._publish_selection(was_active)

    def _handle(self, msg: JointState, *, name: str) -> None:
        """
        Record msg as the latest sample from `name`, regardless of whether it's active.

        Kept up to date even while inactive so there's an immediate ramp target the moment
        this input becomes active - no stalling on the first tick after a switch.
        """
        inp = next(i for i in self._inputs if i['name'] == name)
        try:
            positions = joint_positions(msg)
        except ValueError as exc:
            self.get_logger().warning(
                f'Ignoring invalid {name} joint command: {exc}', throttle_duration_sec=5.0
            )
            return
        inp['latest'] = positions

    def _on_switch(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
        *,
        name: str,
    ) -> SetBool.Response:
        """Set one of the three source switches; always accepted, and remembered."""
        was_active = self._active_input_name()
        self._switches[name] = bool(request.data)
        self._switch_pubs[name].publish(Bool(data=self._switches[name]))
        self._publish_selection(was_active)
        response.success = True
        response.message = (
            f"'{name}' -> {request.data}; chosen input: {self._chosen_name()}"
            + ('' if self._enabled else ' (teleop is off: MoveIt is in control)')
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
        name = self._active_input_name()
        active = next((i for i in self._inputs if i['name'] == name), None)
        if active is None:
            return  # the chosen input is not configured: the arm holds
        target = active['latest']
        if target is None:
            return  # nothing published on the chosen input yet: the arm holds

        if self._last_output is None:
            self._last_output = dict(target)
        else:
            dt = self._timer.timer_period_ns * 1e-9
            max_velocity, default_velocity = self._max_velocity, self._default_velocity
            cap = active.get('max_velocity', 0.0)
            if cap > 0.0:
                max_velocity = {
                    joint: min(max_velocity.get(joint, default_velocity), cap) for joint in target
                }
                default_velocity = min(default_velocity, cap)
            # velocity_clamped_step's output only has target's keys, so joints no longer
            # present in the chosen input's own message shape are dropped for free.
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
