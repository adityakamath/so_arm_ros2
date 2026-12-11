#!/usr/bin/env python3
"""
Make the follower track a leader arm through MoveIt Servo (move_group.launch.py leader_servo).

Optional: follower.launch.py tracks a leader through so_arm_controller instead, which is faster.

Arm joints: every cycle, each joint's error (leader - follower) becomes a joint-jog velocity,
gain * error, capped at max_velocity and zeroed inside a small deadband, sent to Servo as a
control_msgs/JointJog. Servo then applies MoveIt's joint limits and collision checking before
anything reaches forward_position_controller. Servo stops the arm by itself when commands stop
(incoming_command_timeout), so a stale leader simply stops the jogging.

Gripper: Servo doesn't cover it (it is its own planning group), so the leader's gripper
position goes to gripper_controller as a ParallelGripperCommand goal, at a limited rate and only
when it has moved.
"""

import time

from control_msgs.action import ParallelGripperCommand
from control_msgs.msg import JointJog
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from so_arm_control.utilities.ros import spin_and_shutdown


def jog_velocities(
    leader: dict[str, float], follower: dict[str, float], joints: list[str],
    gain: float, max_velocity: float, deadband: float,
) -> list[float]:
    """Proportional joint velocities (rad/s) that move follower toward leader, one per joint."""
    velocities = []
    for name in joints:
        error = leader[name] - follower[name]
        if abs(error) <= deadband:
            velocities.append(0.0)
        else:
            velocities.append(max(-max_velocity, min(max_velocity, gain * error)))
    return velocities


class LeaderServoNode(Node):
    """Turns /leader/joint_states into Servo joint jogs (arm) and gripper action goals."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('leader_servo_node', parameter_overrides=parameter_overrides)

        self.declare_parameter('leader_topic', '/leader/joint_states')
        self.declare_parameter('follower_topic', 'joint_states')
        self.declare_parameter('jog_topic', 'servo_node/delta_joint_cmds')
        self.declare_parameter('arm_joints', [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint',
            'wrist_flex_joint', 'wrist_roll_joint',
        ])
        self.declare_parameter('gain', 3.0)  # 1/s: rad/s of jog per rad of error
        self.declare_parameter('max_velocity', 1.5)  # rad/s per joint, before Servo's own limits
        self.declare_parameter('deadband', 0.005)  # rad
        self.declare_parameter('publish_rate', 50.0)  # Hz, Servo's publish_period is 0.02 s
        self.declare_parameter('stale_timeout', 0.2)  # s without fresh states -> stop jogging
        self.declare_parameter('gripper_joint', 'gripper_joint')
        self.declare_parameter('gripper_action', 'gripper_controller/gripper_cmd')
        self.declare_parameter('gripper_deadband', 0.02)  # rad
        self.declare_parameter('gripper_rate', 10.0)  # Hz, max goal rate

        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self._arm_joints = list(p('arm_joints'))
        self._gain = float(p('gain'))
        self._max_velocity = float(p('max_velocity'))
        self._deadband = float(p('deadband'))
        self._stale_timeout = float(p('stale_timeout'))
        self._gripper_joint = p('gripper_joint')
        self._gripper_deadband = float(p('gripper_deadband'))
        self._gripper_period = 1.0 / float(p('gripper_rate'))

        self._leader: dict[str, float] = {}
        self._follower: dict[str, float] = {}
        self._leader_time = 0.0
        self._follower_time = 0.0
        self._last_gripper_goal: float | None = None
        self._last_gripper_time = 0.0
        self._was_tracking = False

        self.create_subscription(JointState, p('leader_topic'), self._on_leader, 10)
        self.create_subscription(JointState, p('follower_topic'), self._on_follower, 10)
        self._jog_pub = self.create_publisher(JointJog, p('jog_topic'), 10)
        self._gripper = ActionClient(self, ParallelGripperCommand, p('gripper_action'))
        self.create_timer(1.0 / float(p('publish_rate')), self._tick)

        self.get_logger().info(
            f"Tracking '{p('leader_topic')}' through Servo on '{p('jog_topic')}' "
            f'(gain {self._gain}/s, max {self._max_velocity} rad/s) and the gripper through '
            f"'{p('gripper_action')}'"
        )

    def _on_leader(self, msg: JointState) -> None:
        self._leader.update(zip(msg.name, msg.position))
        self._leader_time = time.monotonic()

    def _on_follower(self, msg: JointState) -> None:
        self._follower.update(zip(msg.name, msg.position))
        self._follower_time = time.monotonic()

    def _tick(self) -> None:
        now = time.monotonic()
        fresh = (now - self._leader_time < self._stale_timeout
                 and now - self._follower_time < self._stale_timeout)
        have_joints = all(j in self._leader and j in self._follower for j in self._arm_joints)
        tracking = fresh and have_joints
        if tracking != self._was_tracking:
            if tracking:
                self.get_logger().info(
                    'Leader and follower states arriving - tracking the leader.'
                )
            else:
                self.get_logger().warning(
                    'Leader or follower joint states missing or stale - not jogging; Servo '
                    'stops the arm.')
            self._was_tracking = tracking
        if not tracking:
            return  # Servo halts on its own after incoming_command_timeout

        jog = JointJog()
        jog.header.stamp = self.get_clock().now().to_msg()
        jog.joint_names = self._arm_joints
        jog.velocities = jog_velocities(
            self._leader, self._follower, self._arm_joints,
            self._gain, self._max_velocity, self._deadband)
        self._jog_pub.publish(jog)
        self._send_gripper(now)

    def _send_gripper(self, now: float) -> None:
        target = self._leader.get(self._gripper_joint)
        if target is None or now - self._last_gripper_time < self._gripper_period:
            return
        if (self._last_gripper_goal is not None
                and abs(target - self._last_gripper_goal) < self._gripper_deadband):
            return
        if not self._gripper.server_is_ready():
            return
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self._gripper_joint]
        goal.command.position = [target]
        self._gripper.send_goal_async(goal)  # a newer goal preempts the previous one
        self._last_gripper_goal = target
        self._last_gripper_time = now


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(LeaderServoNode())


if __name__ == '__main__':
    main()
