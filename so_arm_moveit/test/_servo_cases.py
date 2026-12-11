"""
The Servo test body used by test_moveit_servo_launch.py.

A mixin, not a TestCase, so pytest only collects it through the subclass, which supplies
generate_test_description().
"""

import time

from _moveit_support import ARM_JOINTS, named_states, set_emergency_stop, state_validity
from control_msgs.msg import JointJog
from launch_test_support import controller_states, make_node
from moveit_msgs.msg import CollisionObject, ServoStatus
from moveit_msgs.srv import ApplyPlanningScene, ServoCommandType
import rclpy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray

SERVO_MODE = {
    'forward_position_controller': 'active',
    'gripper_controller': 'active',
    'so_arm_controller': 'inactive',
    'arm_trajectory_controller': 'inactive',
}


def _spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


class ServoCases:

    @classmethod
    def setUpClass(cls, namespace=''):
        cls._node = make_node('test_moveit_servo')
        cls._namespace = namespace
        cls._prefix = f'/{namespace}' if namespace else ''

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()

    def test_launch_switches_the_stack_into_servo_mode(self):
        states = controller_states(self._node, SERVO_MODE, namespace=self._namespace, timeout=90.0)
        for name, state in SERVO_MODE.items():
            self.assertEqual(states.get(name), state, f'{name} is not {state}: {states}')

    def test_joint_jog_moves_the_arm(self):
        controller_states(self._node, SERVO_MODE, namespace=self._namespace, timeout=90.0)
        jog = self._node.create_publisher(
            JointJog, f'{self._prefix}/servo_node/delta_joint_cmds', 10
        )
        nudge = self._node.create_publisher(
            Float64MultiArray, f'{self._prefix}/forward_position_controller/commands', 10
        )
        deadline = time.monotonic() + 90.0
        while (
            jog.get_subscription_count() == 0 or nudge.get_subscription_count() == 0
        ) and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.2)
        self.assertGreater(jog.get_subscription_count(), 0, 'servo_node never started')

        # The apt Servo (Kilted, Jazzy) drops jog input until a command type is set; newer builds
        # infer it. Setting it explicitly works for both.
        switch = self._node.create_client(
            ServoCommandType, f'{self._prefix}/servo_node/switch_command_type'
        )
        self.assertTrue(switch.wait_for_service(timeout_sec=30.0), 'no switch_command_type')
        request = ServoCommandType.Request(command_type=ServoCommandType.Request.JOINT_JOG)
        future = switch.call_async(request)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
        self.assertTrue(future.result() and future.result().success, 'could not set JOINT_JOG')

        # Initialize mock hardware at the existing clear ready pose. SO100 and SO101 zero
        # sit close to joint bounds/contact, so they are unsuitable free-jog fixtures. This
        # existing direct-controller setup path also supplies the state change the installed
        # Servo needs at startup; it is not a collision-checked or real-hardware motion.
        statuses = []
        self._node.create_subscription(
            ServoStatus, f'{self._prefix}/servo_node/status', statuses.append, 10
        )
        latest = {}
        self._node.create_subscription(
            JointState,
            f'{self._prefix}/joint_states',
            lambda m: latest.update(zip(m.name, m.position)),
            10,
        )
        deadline = time.monotonic() + 30.0
        while 'shoulder_pan_joint' not in latest and time.monotonic() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)
        ready = named_states(self._node, namespace=self._namespace)['ready'][1]
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if all(abs(latest[j] - ready[j]) < 0.02 for j in ARM_JOINTS):
                break
            nudge.publish(Float64MultiArray(data=[ready[j] for j in ARM_JOINTS]))
            _spin_for(self._node, 0.05)
        for joint in ARM_JOINTS:
            self.assertAlmostEqual(latest[joint], ready[joint], delta=0.02, msg=joint)
        # Servo starts its loop only once it sees a joint state change after its own subscription
        # has connected. With slow discovery (the first launch on a cold CI machine) the nudge
        # above can land before that, leaving the arm still at ready for good, so keep moving one
        # joint by 0.02 rad until Servo reports a status, then go back to ready.
        step = 0
        deadline = time.monotonic() + 30.0
        while not statuses and time.monotonic() < deadline:
            step += 1
            wiggled = [
                ready[j] + (0.02 if j == 'wrist_roll_joint' and step % 2 else 0.0)
                for j in ARM_JOINTS
            ]
            nudge.publish(Float64MultiArray(data=wiggled))
            _spin_for(self._node, 0.25)
        nudge.publish(Float64MultiArray(data=[ready[j] for j in ARM_JOINTS]))
        _spin_for(self._node, 0.5)

        def jog_pan(speed):
            msg = JointJog()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.joint_names = ['shoulder_pan_joint']
            msg.velocities = [speed]
            jog.publish(msg)
            _spin_for(self._node, 0.01)

        before = latest['shoulder_pan_joint']
        deadline = time.monotonic() + 5.0
        while latest['shoulder_pan_joint'] - before <= 0.1 and time.monotonic() < deadline:
            jog_pan(0.3)
        self.assertTrue(statuses, 'no Servo status received')
        self.assertEqual(statuses[-1].code, ServoStatus.NO_WARNING, statuses[-1].message)
        after = latest['shoulder_pan_joint']
        self.assertGreater(after - before, 0.1, f'pan only moved {before:.3f} -> {after:.3f}')

        # Stop publishing: the configured freshness timeout must stop motion, without a zero jog.
        _spin_for(self._node, 0.5)
        stopped = dict(latest)
        _spin_for(self._node, 0.5)
        for joint in ARM_JOINTS:
            self.assertAlmostEqual(latest[joint], stopped[joint], delta=0.01, msg=joint)

        # A continuing stream of old messages must not restart the arm either.
        stale = JointJog()
        stale.header.stamp = (
            self._node.get_clock().now() - rclpy.duration.Duration(seconds=1.0)
        ).to_msg()
        stale.joint_names = ['shoulder_pan_joint']
        stale.velocities = [0.3]
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            jog.publish(stale)
            _spin_for(self._node, 0.05)
        for joint in ARM_JOINTS:
            self.assertAlmostEqual(latest[joint], stopped[joint], delta=0.01, msg=joint)

        def jog_until_moved():
            start = latest['shoulder_pan_joint']
            deadline = time.monotonic() + 5.0
            while latest['shoulder_pan_joint'] - start < 0.04 and time.monotonic() < deadline:
                jog_pan(0.3)
            self.assertGreater(latest['shoulder_pan_joint'] - start, 0.03)

        jog_until_moved()  # Fresh input resumes jogging after the timeout.
        set_emergency_stop(self._node, True, self._namespace)
        try:
            _spin_for(self._node, 0.3)
            frozen = dict(latest)
            _spin_for(self._node, 0.3)  # Stop sending input before releasing torque.
            for joint in ARM_JOINTS:
                self.assertAlmostEqual(latest[joint], frozen[joint], delta=0.01, msg=joint)
        finally:
            set_emergency_stop(self._node, False, self._namespace)
        _spin_for(self._node, 0.5)
        for joint in ARM_JOINTS:
            self.assertAlmostEqual(latest[joint], frozen[joint], delta=0.01, msg=joint)
        jog_until_moved()  # Recovery requires a fresh command stream.
        _spin_for(self._node, 0.5)

        # Apply an obstacle through MoveGroup, then check Servo sees the same world update.
        scene = self._node.create_client(
            ApplyPlanningScene, f'{self._prefix}/apply_planning_scene'
        )
        self.assertTrue(scene.wait_for_service(timeout_sec=10.0))

        def update_obstacle(add):
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            obstacle = CollisionObject()
            obstacle.id = 'servo_test_obstacle'
            obstacle.header.frame_id = (
                f'{self._namespace}/base_link' if self._namespace else 'base_link'
            )
            obstacle.operation = CollisionObject.ADD if add else CollisionObject.REMOVE
            if add:
                obstacle.primitives = [
                    SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.0, 1.0, 1.0])
                ]
                from geometry_msgs.msg import Pose

                pose = Pose()
                pose.orientation.w = 1.0
                pose.position.z = 0.2
                obstacle.primitive_poses = [pose]
            request.scene.world.collision_objects = [obstacle]
            future = scene.call_async(request)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
            self.assertTrue(future.done() and future.result() and future.result().success)

        try:
            update_obstacle(True)
            self.assertFalse(state_validity(self._node, latest, self._namespace).valid)
            # Servo gets the obstacle through the monitored planning scene topic, which takes
            # longer than 3 s on a loaded Jazzy runner; the check itself is unchanged.
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                jog_pan(0.3)
                if statuses[-1].code == ServoStatus.HALT_FOR_COLLISION:
                    break
            self.assertEqual(
                statuses[-1].code,
                ServoStatus.HALT_FOR_COLLISION,
                'Servo did not receive the MoveGroup obstacle',
            )
            _spin_for(self._node, 0.3)
            halted = dict(latest)
            _spin_for(self._node, 0.3)
            for joint in ARM_JOINTS:
                self.assertAlmostEqual(latest[joint], halted[joint], delta=0.01, msg=joint)
        finally:
            update_obstacle(False)
            self._node.destroy_client(scene)
        self.assertTrue(state_validity(self._node, latest, self._namespace).valid)
        _spin_for(self._node, 0.3)
        jog_until_moved()
        self.assertEqual(statuses[-1].code, ServoStatus.NO_WARNING, statuses[-1].message)
        _spin_for(self._node, 0.5)

        # Record the observed mock response without asserting a real-hardware speed.
        for requested in (0.2, 0.5):
            end = time.monotonic() + 0.4
            while time.monotonic() < end:
                jog_pan(requested)
            start = time.monotonic()
            angle = latest['shoulder_pan_joint']
            while time.monotonic() - start < 1.0:
                jog_pan(requested)
            observed = (latest['shoulder_pan_joint'] - angle) / (time.monotonic() - start)
            print(
                f'mock Servo requested {requested:.3f}, observed {observed:.3f} rad/s', flush=True
            )
            self.assertGreater(observed, requested * 0.3)
            self.assertLess(observed, requested * 0.7)

        # Jog into the positive pan limit, hold the command, then retreat.
        deadline = time.monotonic() + 15.0
        while statuses[-1].code != ServoStatus.JOINT_BOUND and time.monotonic() < deadline:
            jog_pan(0.5)
        self.assertEqual(statuses[-1].code, ServoStatus.JOINT_BOUND, statuses[-1].message)
        _spin_for(self._node, 0.3)
        halted = latest['shoulder_pan_joint']
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            jog_pan(0.5)
        self.assertAlmostEqual(latest['shoulder_pan_joint'], halted, delta=0.02)
        end = time.monotonic() + 3.0
        while latest['shoulder_pan_joint'] > halted - 0.05 and time.monotonic() < end:
            jog_pan(-0.3)
        self.assertLess(latest['shoulder_pan_joint'], halted - 0.05)
