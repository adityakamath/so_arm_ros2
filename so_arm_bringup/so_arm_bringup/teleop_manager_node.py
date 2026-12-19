#!/usr/bin/env python3
"""
Who commands the arm: MoveIt (the default) or the teleop input.

The motion controllers MoveIt uses (arm_trajectory_controller, gripper_controller) and the one
the teleop path uses (so_arm_controller) claim the same joints, so only one set can be active.
This node owns the switch between them, as one SetBool service:

  moveit true   : MoveIt is in control (the default).
  moveit false  : so_arm_controller writes joint positions to the arm (a leader arm's joint
                  states, or the JointState messages your own node publishes). MoveIt's
                  controllers stop and so_arm_controller starts.

Starting teleop (moveit false) is refused while the e-stop is active and while MoveIt is
executing a trajectory. A latched Bool topic tells everything else which of the two is in
control: `moveit_active` (true while MoveIt is; joint_state_switch_node and the leader watchdog
invert it). `initial_moveit` false starts teleop
once everything is up (follower.launch.py's `moveit` argument).
"""

from dataclasses import dataclass
import threading

from action_msgs.msg import GoalStatus, GoalStatusArray
from controller_manager_msgs.srv import ListControllers, SwitchController
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from so_arm_control.utilities.ros import LATCHED_BOOL_QOS, spin_and_shutdown
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

EXECUTING = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


@dataclass
class TeleopState:
    """Whether teleop is on, and what a request may do. No ROS, so it is unit-testable."""

    teleop: bool = False
    estop: bool = False
    moveit_busy: bool = False

    def check(self, teleop: bool) -> tuple[bool, str, bool]:
        """Return (allowed, message, nothing_to_do) for a request; changes nothing."""
        if teleop == self.teleop:
            return True, 'already in teleop mode' if teleop else 'already in MoveIt mode', True
        if not teleop:
            return True, 'MoveIt is in control', False
        if self.estop:
            return False, 'the e-stop is active', False
        if self.moveit_busy:
            return False, 'MoveIt is executing a trajectory', False
        return True, 'teleop is in control', False


class TeleopManagerNode(Node):

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('teleop_manager_node', parameter_overrides=parameter_overrides)
        self.declare_parameter(
            'moveit_controllers', ['arm_trajectory_controller', 'gripper_controller']
        )
        self.declare_parameter('teleop_controllers', ['so_arm_controller'])
        self.declare_parameter('controller_manager', 'controller_manager')
        self.declare_parameter('estop_status_topic', 'emergency_stop_active')
        self.declare_parameter(
            'moveit_status_topic',
            'arm_trajectory_controller/follow_joint_trajectory/_action/status',
        )
        self.declare_parameter('initial_moveit', True)
        self.declare_parameter('service_timeout', 5.0)

        self._state = TeleopState()
        self._moveit = list(self.get_parameter('moveit_controllers').value)
        self._teleop = list(self.get_parameter('teleop_controllers').value)
        self._timeout = float(self.get_parameter('service_timeout').value)

        # The service callback blocks on the controller manager, so it runs in its own
        # (re-entrant) group on a multi-threaded executor while the subscriptions stay responsive.
        group = ReentrantCallbackGroup()
        status_group = MutuallyExclusiveCallbackGroup()
        manager = self.get_parameter('controller_manager').value
        self._switch_controller = self.create_client(
            SwitchController, f'{manager}/switch_controller', callback_group=group
        )
        self._list_controllers = self.create_client(
            ListControllers, f'{manager}/list_controllers', callback_group=group
        )
        self.create_service(SetBool, 'moveit', self._on_request, callback_group=group)
        self._moveit_pub = self.create_publisher(Bool, 'moveit_active', LATCHED_BOOL_QOS)
        self._moveit_pub.publish(Bool(data=True))
        self.create_subscription(
            Bool,
            self.get_parameter('estop_status_topic').value,
            lambda msg: setattr(self._state, 'estop', msg.data),
            LATCHED_BOOL_QOS,
            callback_group=status_group,
        )
        self.create_subscription(
            GoalStatusArray,
            self.get_parameter('moveit_status_topic').value,
            self._on_moveit_status,
            10,
            callback_group=status_group,
        )
        self._seen_ready = False
        self._lock = threading.Lock()  # one switch at a time; a repeated request is a no-op
        self._initial_timer = (
            self.create_timer(1.0, self._track_initial, callback_group=group)
            if not self.get_parameter('initial_moveit').value
            else None
        )
        self.get_logger().info('teleop_manager_node ready (MoveIt in control)')

    def _on_moveit_status(self, msg: GoalStatusArray) -> None:
        self._state.moveit_busy = any(s.status in EXECUTING for s in msg.status_list)

    def _controllers_ready(self, teleop: bool | None = None) -> bool:
        """
        Say whether every motion controller is loaded and the active set is running.

        `teleop` says which set should be active; None = the current state.

        Switching earlier would interfere with the launch's own controller start-up.
        """
        client = self._list_controllers
        if not client.wait_for_service(timeout_sec=0.5):
            return False
        try:
            result = client.call(ListControllers.Request(), timeout_sec=self._timeout)
        except TimeoutError:
            return False  # a busy controller manager: not ready yet
        if result is None:
            return False
        states = {c.name: c.state for c in result.controller}
        if teleop is None:
            teleop = self._state.teleop
        active = self._teleop if teleop else self._moveit
        return all(name in states for name in self._moveit + self._teleop) and all(
            states[name] == 'active' for name in active
        )

    def _track_initial(self) -> None:
        self._initial_timer.cancel()
        # The launch's controller spawners finish a moment after the controllers are loaded;
        # switching in between makes a spawner fail, so wait until two checks, a period apart,
        # both see the controllers ready.
        ready = self._controllers_ready()
        settled = ready and self._seen_ready
        self._seen_ready = ready
        if not settled:  # the stack is still starting; look again in a second
            self._initial_timer.reset()
            return
        ok, message = self._set(True)
        if not ok:
            self.get_logger().warning(f'initial teleop failed: {message}; retrying')
            self._initial_timer.reset()

    def _on_request(self, request, response):
        # The service is `moveit`: data true = MoveIt in control, false = teleop.
        response.success, response.message = self._set(not request.data)
        return response

    def _set_controllers(self, teleop: bool) -> None:
        client = self._switch_controller
        if not client.wait_for_service(timeout_sec=self._timeout):
            raise RuntimeError('controller_manager is not available')
        request = SwitchController.Request()
        request.activate_controllers = self._teleop if teleop else self._moveit
        request.deactivate_controllers = self._moveit if teleop else self._teleop
        request.strictness = SwitchController.Request.STRICT
        request.timeout.sec = int(self._timeout)
        try:
            result = client.call(request, timeout_sec=self._timeout)
        except TimeoutError:
            # The controller manager can take longer than the timeout on real hardware. Treat it
            # like a refusal (and check the result below) instead of crashing this node.
            result = None
        if (result is None or not result.ok) and not self._controllers_ready(teleop):
            raise RuntimeError('controller_manager refused the controller switch')

    def _set(self, teleop: bool) -> tuple[bool, str]:
        with self._lock:
            return self._set_locked(teleop)

    def _set_locked(self, teleop: bool) -> tuple[bool, str]:
        allowed, message, nothing_to_do = self._state.check(teleop)
        if not allowed or nothing_to_do:
            return allowed, message
        if not self._controllers_ready():
            return False, 'the controllers are not up yet'
        try:
            if teleop:
                self._set_controllers(True)  # then the input, so it never commands a dead stack
                self._publish(True)
            else:
                self._publish(False)  # stop forwarding first, then hand the joints back
                self._set_controllers(False)
        except RuntimeError as exc:
            self.get_logger().error(f"teleop {'on' if teleop else 'off'}: {exc}")
            self._publish(False)
            return False, str(exc)
        self.get_logger().info(message)
        return True, message

    def _publish(self, teleop: bool) -> None:
        self._state.teleop = teleop
        self._moveit_pub.publish(Bool(data=not teleop))


def main(args=None):
    rclpy.init(args=args)
    node = TeleopManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_and_shutdown(node, executor=executor)


if __name__ == '__main__':
    main()
