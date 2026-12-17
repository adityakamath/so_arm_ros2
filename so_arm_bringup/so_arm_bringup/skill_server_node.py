#!/usr/bin/env python3
"""
Skill server: pick, place and move-to-pose actions on top of MoveIt, for a vision or AI client.

The client sends poses (any TF frame) as runtime data; this node switches `tracking` off so MoveIt
is in control, runs the steps, and puts `tracking` back as it found it. Every request ends with a
result code (so_arm_interfaces/ResultCode) and a message: "unreachable" and "collision" are normal
outcomes. One request runs at a time; cancel stops the arm where it is. The e-stop always wins.

A pick is a sequence: open the gripper, plan to the pre-grasp pose, move in a straight line to the
grasp, close and check the jaw, retreat in a straight line. A place mirrors it.
"""

import math
import threading

from control_msgs.action import ParallelGripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    BoundingVolume,
    CollisionObject,
    Constraints,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from so_arm_bringup import skills
from so_arm_control.utilities.ros import LATCHED_BOOL_QOS
from so_arm_interfaces.action import Gripper, MoveToPose, Pick, Place
from so_arm_interfaces.srv import AddObject, CheckPose, RemoveObject
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped with the TF buffer)
from tf2_ros import Buffer, TransformListener


class SkillServerNode(Node):

    def __init__(self):
        super().__init__('skill_server_node')
        for name, default in (
            ('base_frame', 'base_link'),
            ('group', 'manipulator'),
            ('ee_link', 'end_effector_link'),
            ('gripper_joint', 'gripper_joint'),
            # Jaw positions; the stock claw is open at the middle of its range and closed at the
            # upper limit (see teleop_ik_node's gripper_open_fraction). Check on your gripper.
            ('gripper_open', -0.86),
            ('gripper_closed', 0.225),
            ('gripper_lower', -1.95),
            ('gripper_upper', 0.225),
            ('grasp_min_gap', 0.1),  # rad the jaw must stop short of fully closed to hold something
            ('pre_distance', 0.08),
            ('retreat_distance', 0.08),
            ('velocity_scale', 0.1),
            ('min_path_fraction', 0.95),
            ('min_z', -0.01),  # poses below this (m, base frame) are refused
            ('planning_time', 5.0),
            ('position_tolerance', 0.005),
            ('orientation_tolerance', 0.3),
            ('call_timeout', 30.0),
            ('touch_links', ['gripper_link', 'moving_jaw_link', 'end_effector_link']),
        ):
            self.declare_parameter(name, default)
        self._p = lambda name: self.get_parameter(name).value

        group = ReentrantCallbackGroup()
        self._group = group
        self._lock = threading.Lock()
        self._tracking_active = False
        self._estop = False
        self._gripper_position = None
        self._held = None  # id of the attached object, if any
        self._cancel_handles = []  # goals of ours that a cancel request should cancel

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self.create_subscription(Bool, 'tracking_active', self._on_tracking, LATCHED_BOOL_QOS)
        self.create_subscription(Bool, 'emergency_stop_active', self._on_estop, LATCHED_BOOL_QOS)
        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)

        self._move_group = ActionClient(self, MoveGroup, 'move_action', callback_group=group)
        self._execute = ActionClient(
            self, ExecuteTrajectory, 'execute_trajectory', callback_group=group
        )
        self._gripper = ActionClient(
            self, ParallelGripperCommand, 'gripper_controller/gripper_cmd', callback_group=group
        )
        self._cartesian = self.create_client(
            GetCartesianPath, 'compute_cartesian_path', callback_group=group
        )
        self._scene = self.create_client(
            ApplyPlanningScene, 'apply_planning_scene', callback_group=group
        )
        self._tracking = self.create_client(SetBool, 'tracking', callback_group=group)

        for name, kind, execute in (
            ('pick', Pick, self._pick),
            ('place', Place, self._place),
            ('move_to_pose', MoveToPose, self._move_to_pose),
            ('gripper', Gripper, self._gripper_goal),
        ):
            ActionServer(
                self,
                kind,
                name,
                execute_callback=self._runner(kind, execute),
                cancel_callback=self._on_cancel,
                callback_group=group,
            )
        self.create_service(CheckPose, 'check_pose', self._check_pose, callback_group=group)
        self.create_service(AddObject, 'add_object', self._add_object, callback_group=group)
        self.create_service(RemoveObject, 'remove_object', self._remove_object, callback_group=group)
        self.get_logger().info('Skill server ready: pick, place, move_to_pose, gripper.')

    # --- state ---------------------------------------------------------------------------------

    def _on_tracking(self, msg: Bool) -> None:
        self._tracking_active = msg.data

    def _on_estop(self, msg: Bool) -> None:
        self._estop = msg.data

    def _on_joint_states(self, msg: JointState) -> None:
        if self._p('gripper_joint') in msg.name:
            self._gripper_position = msg.position[msg.name.index(self._p('gripper_joint'))]

    def _on_cancel(self, goal_handle) -> CancelResponse:
        for handle in list(self._cancel_handles):  # stop the arm where it is
            handle.cancel_goal_async()
        return CancelResponse.ACCEPT

    # --- blocking helpers (run in an executor thread, never in a callback that spins) ----------

    def _wait(self, future, what: str):
        """Block until the future is done; the executor keeps spinning in its other threads."""
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self._p('call_timeout')):
            raise skills.SkillError(skills.EXECUTION_FAILED, f'timed out waiting for {what}')
        return future.result()

    def _call(self, client, request, what: str):
        if not client.wait_for_service(timeout_sec=2.0):
            raise skills.SkillError(skills.EXECUTION_FAILED, f'{what} is not available')
        return self._wait(client.call_async(request), what)

    def _send(self, client, goal, what: str, goal_handle, wait: float | None = None):
        """Send an action goal, follow it to its result, and cancel it if the request is canceled."""
        if not client.wait_for_server(timeout_sec=2.0):
            raise skills.SkillError(skills.EXECUTION_FAILED, f'{what} is not available')
        handle = self._wait(client.send_goal_async(goal), what)
        if not handle.accepted:
            raise skills.SkillError(skills.EXECUTION_FAILED, f'{what} rejected the goal')
        self._cancel_handles.append(handle)
        try:
            result_future = handle.get_result_async()
            done = threading.Event()
            result_future.add_done_callback(lambda _: done.set())
            timeout = wait or 120.0
            if not done.wait(timeout):
                handle.cancel_goal_async()
                raise skills.SkillError(skills.EXECUTION_FAILED, f'{what} timed out')
            return result_future.result().result
        finally:
            self._cancel_handles.remove(handle)

    def _check(self, goal_handle) -> None:
        if self._estop:
            raise skills.SkillError(skills.ESTOP, 'the e-stop is active')
        if goal_handle.is_cancel_requested:
            raise skills.SkillError(skills.CANCELED, 'canceled')

    def _feedback(self, goal_handle, kind, step: str) -> None:
        self._check(goal_handle)
        goal_handle.publish_feedback(kind.Feedback(step=step))

    # --- request runner --------------------------------------------------------------------------

    def _runner(self, kind, body):
        def execute(goal_handle):
            result = kind.Result()
            if not self._lock.acquire(blocking=False):
                result.code, result.message = skills.BUSY, 'another request is running'
                goal_handle.abort()
                return result
            previous = None
            try:
                self._check(goal_handle)
                if kind is not Gripper:
                    previous = self._set_tracking(False)
                body(goal_handle, result)
                result.code = skills.OK
                result.message = result.message or 'done'
                goal_handle.succeed()
            except skills.SkillError as error:
                result.code, result.message = error.code, error.message
                if error.code == skills.CANCELED:
                    goal_handle.canceled()
                else:
                    goal_handle.abort()
                self.get_logger().warning(f'{kind.__name__}: {error.message}')
            except Exception as error:  # a bug must not leave the arm's mode changed
                result.code, result.message = skills.EXECUTION_FAILED, f'internal error: {error}'
                goal_handle.abort()
                self.get_logger().error(f'{kind.__name__}: {error!r}')
            finally:
                if previous:
                    try:
                        self._set_tracking(True)
                    except skills.SkillError as error:
                        result.message += f' ({error.message}; tracking is off)'
                self._lock.release()
            return result

        return execute

    def _set_tracking(self, value: bool):
        """Set `tracking`; return whether it was on before (so the caller can restore it)."""
        was = self._tracking_active
        if was == value:
            return was
        response = self._call(self._tracking, SetBool.Request(data=value), '/tracking')
        if not response.success:
            raise skills.SkillError(skills.EXECUTION_FAILED, f'/tracking: {response.message}')
        return was

    # --- poses and constraints -------------------------------------------------------------------

    def _to_base(self, pose: PoseStamped) -> PoseStamped:
        """Return the pose in the base frame; refuse bad or unknown ones."""
        if not pose.header.frame_id:
            raise skills.SkillError(skills.INVALID_REQUEST, 'the pose has no frame_id')
        q = pose.pose.orientation
        pose = PoseStamped(header=pose.header, pose=pose.pose)
        norm = skills.validate_pose(
            (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z),
            (q.x, q.y, q.z, q.w),
        )
        pose.pose.orientation.x, pose.pose.orientation.y = norm[0], norm[1]
        pose.pose.orientation.z, pose.pose.orientation.w = norm[2], norm[3]
        pose.header.stamp = rclpy.time.Time().to_msg()  # latest available transform
        try:
            out = self._tf.transform(pose, self._p('base_frame'), timeout=rclpy.duration.Duration(seconds=1.0))
        except Exception as error:
            raise skills.SkillError(
                skills.INVALID_REQUEST, f"no transform from '{pose.header.frame_id}': {error}"
            ) from error
        skills.validate_pose(
            (out.pose.position.x, out.pose.position.y, out.pose.position.z),
            (0.0, 0.0, 0.0, 1.0),
            self._p('min_z'),
        )
        return out

    def _ee_orientation(self):
        """Return the end effector's current orientation in the base frame."""
        try:
            tf = self._tf.lookup_transform(
                self._p('base_frame'), self._p('ee_link'), rclpy.time.Time()
            )
        except Exception as error:
            raise skills.SkillError(
                skills.EXECUTION_FAILED, f'the end effector pose is unknown: {error}'
            ) from error
        return tf.transform.rotation

    def _pose_at(self, base: PoseStamped, position, orientation) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self._p('base_frame')
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
        pose.pose.orientation = orientation
        return pose

    def _constraints(self, pose: PoseStamped, orientation: bool) -> Constraints:
        tolerance = self._p('position_tolerance')
        region = BoundingVolume(
            primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance])],
            primitive_poses=[Pose(position=pose.pose.position, orientation=pose.pose.orientation)],
        )
        constraints = Constraints(
            position_constraints=[
                PositionConstraint(
                    header=pose.header,
                    link_name=self._p('ee_link'),
                    constraint_region=region,
                    weight=1.0,
                )
            ]
        )
        if orientation:
            t = self._p('orientation_tolerance')
            constraints.orientation_constraints = [
                OrientationConstraint(
                    header=pose.header,
                    link_name=self._p('ee_link'),
                    orientation=pose.pose.orientation,
                    absolute_x_axis_tolerance=t,
                    absolute_y_axis_tolerance=t,
                    absolute_z_axis_tolerance=t,
                    weight=1.0,
                )
            ]
        return constraints

    def _plan(self, goal_handle, kind, pose: PoseStamped, orientation: bool, speed=0.0, plan_only=False):
        """Plan (and execute unless plan_only) to a pose with MoveGroup; raise on failure."""
        scale = speed if speed > 0 else self._p('velocity_scale')
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = self._p('group')
        request.num_planning_attempts = 5
        request.allowed_planning_time = float(self._p('planning_time'))
        request.max_velocity_scaling_factor = float(scale)
        request.max_acceleration_scaling_factor = float(scale)
        request.start_state.is_diff = True
        request.goal_constraints = [self._constraints(pose, orientation)]
        goal.planning_options.plan_only = plan_only
        result = self._send(self._move_group, goal, 'move_group', goal_handle)
        code = skills.map_moveit_error(result.error_code.val)
        if code != skills.OK:
            raise skills.SkillError(code, f'MoveIt error {result.error_code.val}')

    def _straight(self, goal_handle, pose: PoseStamped) -> None:
        """Move the end effector in a straight line to `pose` (keeps the planned path complete)."""
        request = GetCartesianPath.Request()
        request.header.frame_id = self._p('base_frame')
        request.start_state.is_diff = True
        request.group_name = self._p('group')
        request.link_name = self._p('ee_link')
        request.waypoints = [pose.pose]
        request.max_step = 0.005
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = float(self._p('velocity_scale'))
        request.max_acceleration_scaling_factor = float(self._p('velocity_scale'))
        response = self._call(self._cartesian, request, 'compute_cartesian_path')
        if response.error_code.val != 1:
            raise skills.SkillError(
                skills.map_moveit_error(response.error_code.val),
                f'straight-line path: MoveIt error {response.error_code.val}',
            )
        skills.check_path_fraction(response.fraction, self._p('min_path_fraction'))
        execute = ExecuteTrajectory.Goal(trajectory=response.solution)
        result = self._send(self._execute, execute, 'execute_trajectory', goal_handle)
        if result.error_code.val != 1:
            raise skills.SkillError(
                skills.EXECUTION_FAILED, f'executing the straight line: MoveIt error {result.error_code.val}'
            )

    def _jaw(self, goal_handle, target: float):
        """Move the gripper; return (position, stalled)."""
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self._p('gripper_joint')]
        goal.command.position = [float(target)]
        result = self._send(self._gripper, goal, 'the gripper', goal_handle, wait=15.0)
        position = result.state.position[0] if result.state.position else target
        return position, bool(result.stalled)

    # --- scene -----------------------------------------------------------------------------------

    def _apply(self, scene: PlanningScene) -> None:
        scene.is_diff = True
        response = self._call(self._scene, ApplyPlanningScene.Request(scene=scene), 'planning scene')
        if not response.success:
            raise skills.SkillError(skills.EXECUTION_FAILED, 'the planning scene was not updated')

    def _object(self, object_id: str, kind: str, pose: PoseStamped, size, operation) -> CollisionObject:
        if kind == 'box':
            primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size.x, size.y, size.z])
        elif kind == 'cylinder':
            primitive = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[size.z, size.x])
        else:
            raise skills.SkillError(skills.INVALID_REQUEST, f"kind must be 'box' or 'cylinder', not '{kind}'")
        if not all(math.isfinite(v) and v > 0 for v in primitive.dimensions):
            raise skills.SkillError(skills.INVALID_REQUEST, 'the object size must be positive')
        return CollisionObject(
            header=pose.header,
            id=object_id,
            primitives=[primitive],
            primitive_poses=[pose.pose],
            operation=operation,
        )

    def _attach(self, object_id: str, pose: PoseStamped, size) -> None:
        obj = self._object(object_id, 'box', pose, size, CollisionObject.ADD)
        obj.header.frame_id = self._p('base_frame')
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [
            AttachedCollisionObject(
                link_name=self._p('ee_link'),
                object=obj,
                touch_links=list(self._p('touch_links')),
            )
        ]
        self._apply(scene)
        self._held = object_id

    def _detach_and_remove(self, object_id: str) -> None:
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [
            AttachedCollisionObject(
                link_name=self._p('ee_link'),
                object=CollisionObject(id=object_id, operation=CollisionObject.REMOVE),
            )
        ]
        scene.world.collision_objects = [CollisionObject(id=object_id, operation=CollisionObject.REMOVE)]
        self._apply(scene)
        if self._held == object_id:
            self._held = None

    # --- skills ----------------------------------------------------------------------------------

    def _approach_poses(self, pose: PoseStamped, approach, pre_distance: float, orientation: bool):
        """Return (pre pose, target pose) in the base frame, with a usable orientation."""
        direction = skills.unit((approach.x, approach.y, approach.z))
        target = self._to_base(pose)
        position = (target.pose.position.x, target.pose.position.y, target.pose.position.z)
        pre = self._pose_at(
            target,
            skills.pre_pose_position(position, direction, pre_distance),
            target.pose.orientation,
        )
        return pre, target, direction

    def _pick(self, goal_handle, result) -> None:
        goal = goal_handle.request
        pre_distance = skills.distance_or_default(goal.pre_grasp_distance, self._p('pre_distance'))
        retreat = skills.distance_or_default(goal.retreat_distance, self._p('retreat_distance'))
        pre, target, direction = self._approach_poses(
            goal.grasp_pose, goal.approach, pre_distance, goal.constrain_orientation
        )
        self._feedback(goal_handle, Pick, 'opening')
        self._jaw(goal_handle, self._p('gripper_open'))
        self._feedback(goal_handle, Pick, 'pre_grasp')
        self._plan(goal_handle, Pick, pre, goal.constrain_orientation)
        # The straight lines keep the orientation the planner arrived with.
        keep = target if goal.constrain_orientation else None
        orientation = target.pose.orientation if keep else self._ee_orientation()
        self._feedback(goal_handle, Pick, 'approach')
        self._straight(goal_handle, self._pose_at(target, _xyz(target), orientation))
        self._feedback(goal_handle, Pick, 'closing')
        position, _ = self._jaw(goal_handle, self._p('gripper_closed'))
        self._feedback(goal_handle, Pick, 'verify')
        if not skills.jaw_holds_something(position, self._p('gripper_closed'), self._p('grasp_min_gap')):
            self._jaw(goal_handle, self._p('gripper_open'))
            raise skills.SkillError(skills.GRASP_FAILED, 'the gripper closed on nothing')
        if goal.object_id and any((goal.object_size.x, goal.object_size.y, goal.object_size.z)):
            self._attach(goal.object_id, target, goal.object_size)
        self._feedback(goal_handle, Pick, 'retreat')
        out = skills.retreat_position(_xyz(target), direction, retreat)
        self._straight(goal_handle, self._pose_at(target, out, orientation))
        result.message = f'picked, jaw at {position:.3f}'

    def _place(self, goal_handle, result) -> None:
        goal = goal_handle.request
        pre_distance = skills.distance_or_default(goal.pre_place_distance, self._p('pre_distance'))
        retreat = skills.distance_or_default(goal.retreat_distance, self._p('retreat_distance'))
        pre, target, direction = self._approach_poses(
            goal.place_pose, goal.approach, pre_distance, goal.constrain_orientation
        )
        self._feedback(goal_handle, Place, 'pre_place')
        self._plan(goal_handle, Place, pre, goal.constrain_orientation)
        orientation = target.pose.orientation if goal.constrain_orientation else self._ee_orientation()
        self._feedback(goal_handle, Place, 'approach')
        self._straight(goal_handle, self._pose_at(target, _xyz(target), orientation))
        if goal.release:
            self._feedback(goal_handle, Place, 'opening')
            self._jaw(goal_handle, self._p('gripper_open'))
            if self._held:
                self._detach_and_remove(self._held)
        self._feedback(goal_handle, Place, 'retreat')
        out = skills.retreat_position(_xyz(target), direction, retreat)
        self._straight(goal_handle, self._pose_at(target, out, orientation))
        result.message = 'placed' if goal.release else 'at the place pose, still holding'

    def _move_to_pose(self, goal_handle, result) -> None:
        goal = goal_handle.request
        if not (math.isfinite(goal.speed_scale) and 0.0 <= goal.speed_scale <= 1.0):
            raise skills.SkillError(skills.INVALID_REQUEST, 'speed_scale must be 0..1')
        target = self._to_base(goal.pose)
        self._feedback(goal_handle, MoveToPose, 'executing')
        self._plan(goal_handle, MoveToPose, target, not goal.position_only, goal.speed_scale)
        result.message = 'reached the pose'

    def _gripper_goal(self, goal_handle, result) -> None:
        goal = goal_handle.request
        target = skills.gripper_target(
            goal.command,
            goal.position,
            self._p('gripper_open'),
            self._p('gripper_closed'),
            self._p('gripper_lower'),
            self._p('gripper_upper'),
        )
        self._feedback(goal_handle, Gripper, goal.command)
        result.position, result.stalled = self._jaw(goal_handle, target)
        result.message = 'stalled before the goal' if result.stalled else 'reached the goal'

    # --- services --------------------------------------------------------------------------------

    def _check_pose(self, request, response):
        try:
            target = self._to_base(request.pose)
            self._plan(_NoCancel(), CheckPose, target, not request.position_only, plan_only=True)
            response.reachable, response.code, response.message = True, skills.OK, 'reachable'
        except skills.SkillError as error:
            response.reachable, response.code, response.message = False, error.code, error.message
        return response

    def _add_object(self, request, response):
        try:
            pose = self._to_base(request.pose)
            scene = PlanningScene()
            scene.world.collision_objects = [
                self._object(request.id, request.kind, pose, request.size, CollisionObject.ADD)
            ]
            self._apply(scene)
            response.success, response.message = True, f"added '{request.id}'"
        except skills.SkillError as error:
            response.success, response.message = False, error.message
        return response

    def _remove_object(self, request, response):
        try:
            self._detach_and_remove(request.id)
            response.success, response.message = True, f"removed '{request.id}'"
        except skills.SkillError as error:
            response.success, response.message = False, error.message
        return response


class _NoCancel:
    """Stands in for a goal handle where there is none (a service call)."""

    is_cancel_requested = False


def _xyz(pose: PoseStamped) -> tuple:
    return (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)


def main(args=None):
    rclpy.init(args=args)
    node = SkillServerNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
