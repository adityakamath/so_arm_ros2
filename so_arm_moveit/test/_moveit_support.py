"""
Shared pieces of so_arm_moveit's launch_testing integration tests.

They run the real stack - control (mock STS hardware) and move_group - and talk to it through
the same action MoveIt's RViz panel uses. They need MoveIt installed and are skipped without it
(the launch-helper unit tests in test_launch_helpers.py don't).
"""

import re
import signal
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
    PackageNotFoundError,
)
import launch
import launch.actions
import launch.launch_description_sources
import launch.substitutions
import launch_ros.substitutions
import launch_testing.actions
import pytest
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

ARM_JOINTS = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
]
# A joint-space goal inside both models' limits, away from the start pose and from collisions
# (test_moveit_config.py checks that for every model).
JOINT_GOAL = {
    'shoulder_pan_joint': 0.4,
    'shoulder_lift_joint': 0.5,
    'elbow_flex_joint': -0.5,
    'wrist_flex_joint': 0.3,
    'wrist_roll_joint': 0.0,
}
# Where the arm ends up vs the goal: the mock servos lag a little at MoveIt's speeds.
SETTLED_TOLERANCE = 0.08


def require_moveit(*extra_packages):
    """Skip the whole test module unless the required MoveIt packages are installed."""
    for package in (
        'moveit_ros_move_group',
        'moveit_kinematics',
        'moveit_planners_ompl',
        'moveit_simple_controller_manager',
        'moveit_msgs',
        *extra_packages,
    ):
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            pytest.skip(f'{package} is not installed', allow_module_level=True)


def known_moveit_shutdown_issue(returncode, output=''):
    """
    Recognize the upstream MoveItCpp destructor crash from its shutdown output.

    The upstream MoveIt teardown crash: move_group segfaults while deleting MoveItCpp (seen on
    macOS and on Linux, Jazzy 2.12 and Kilted 2.14, with and without a namespace). Recognised from
    its own output - the crash comes after the 'Deleting MoveItCpp' log line - so a crash anywhere
    else, or any other abnormal exit, is still reported.
    """
    segfault = returncode == -signal.SIGSEGV or re.search(
        r'move_group-\d+\]: process has died.*exit code -11', output
    )
    if segfault and 'Deleting MoveItCpp' in output:
        return (
            'MoveIt teardown SIGSEGV while deleting MoveItCpp (upstream); see README limitations'
        )
    return None


def description(
    namespace='', servo=False, wrist_camera_urdf='true', model='so101', kinematics_solver='pick_ik'
):
    """
    Control (mock hardware) and MoveIt start together in the matching controller mode.

    Both get the same wrist_camera_urdf, as they must (the planning model has to match the
    robot).
    """
    control_launch = launch.substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('so_arm_control'),
            'launch',
            'control.launch.py',
        ]
    )
    moveit_launch = launch.substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('so_arm_moveit'),
            'launch',
            'move_group.launch.py',
        ]
    )
    control = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(control_launch),
        launch_arguments={
            'model': model,
            'use_mock': 'true',
            'namespace': namespace,
            'wrist_camera_urdf': wrist_camera_urdf,
            'controller_mode': 'servo' if servo else 'moveit',
        }.items(),
    )
    moveit = launch.actions.IncludeLaunchDescription(
        launch.launch_description_sources.PythonLaunchDescriptionSource(moveit_launch),
        launch_arguments={
            'model': model,
            'rviz': 'false',
            'namespace': namespace,
            'servo': 'true' if servo else 'false',
            'wrist_camera_urdf': wrist_camera_urdf,
            'kinematics_solver': kinematics_solver,
        }.items(),
    )
    return launch.LaunchDescription(
        [
            control,
            moveit,
            launch_testing.actions.ReadyToTest(),
        ]
    ), {'namespace': namespace, 'model': model}


def _prefix(namespace):
    return f'/{namespace}' if namespace else ''


def joint_positions(node, namespace='', timeout=30.0, settle=0.0):
    """{joint: position} from the latest joint_states (optionally after waiting `settle` s)."""
    latest = {}
    sub = node.create_subscription(
        JointState,
        f'{_prefix(namespace)}/joint_states',
        lambda msg: latest.update(zip(msg.name, msg.position)),
        10,
    )
    deadline = time.monotonic() + timeout
    while not latest and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    end = time.monotonic() + settle
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return dict(latest)


def named_states(node, namespace='', timeout=30.0):
    """Read named-state groups and joint values from MoveIt's generated SRDF."""
    service = f'{_prefix(namespace)}/move_group/get_parameters'
    client = node.create_client(GetParameters, service)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'{service} is unavailable')
        future = client.call_async(GetParameters.Request(names=['robot_description_semantic']))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'{service} did not return robot_description_semantic')
        result = future.result()
        if result is None or len(result.values) != 1 or not result.values[0].string_value:
            raise RuntimeError(f'{service} returned no robot_description_semantic')
        root = ET.fromstring(result.values[0].string_value)
    finally:
        node.destroy_client(client)
    return {
        gs.get('name'): (
            gs.get('group'),
            {j.get('name'): float(j.get('value')) for j in gs.iter('joint')},
        )
        for gs in root.iter('group_state')
    }


def set_emergency_stop(node, active, namespace='', timeout=10.0):
    """Use the mock driver's existing stop service to exercise non-moving execution."""
    service = f'{_prefix(namespace)}/emergency_stop'
    client = node.create_client(SetBool, service)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'{service} is unavailable')
        future = client.call_async(SetBool.Request(data=active))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'{service} did not respond')
        result = future.result()
        assert result is not None and result.success, f'{service}: {result}'
    finally:
        node.destroy_client(client)


def state_validity(node, joints, namespace='', timeout=10.0):
    """Ask MoveIt to validate measured joint positions, including the gripper."""
    from moveit_msgs.srv import GetStateValidity

    client = node.create_client(GetStateValidity, f'{_prefix(namespace)}/check_state_validity')
    try:
        assert client.wait_for_service(timeout_sec=timeout), 'state-validity service unavailable'
        request = GetStateValidity.Request()
        request.group_name = 'manipulator'
        request.robot_state.joint_state.name = list(joints)
        request.robot_state.joint_state.position = [float(v) for v in joints.values()]
        request.robot_state.is_diff = True
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        assert future.done() and future.result() is not None, 'state-validity request timed out'
        return future.result()
    finally:
        node.destroy_client(client)


def stalled_execution(node, namespace='', delta=0.4):
    """Attempt a reachable pan move while mock torque is off; return the MoveGroup result."""
    set_emergency_stop(node, True, namespace)
    try:
        before = joint_positions(node, namespace, settle=0.2)
        target = {j: before[j] for j in ARM_JOINTS}
        target['shoulder_pan_joint'] += -delta if before['shoulder_pan_joint'] > 0 else delta
        result = move_to(node, 'manipulator', target, namespace=namespace)
        after = joint_positions(node, namespace)
        for joint in ARM_JOINTS:
            assert abs(after[joint] - before[joint]) < 0.01, (joint, before, after)
    finally:
        set_emergency_stop(node, False, namespace)
    after_release = joint_positions(node, namespace, settle=0.5)
    for joint in ARM_JOINTS:
        assert abs(after_release[joint] - before[joint]) < 0.01, (joint, before, after_release)
    return result


def send_move(
    node,
    group,
    joints,
    namespace='',
    timeout=90.0,
    velocity_scaling=0.3,
    plan_only=False,
    joint_tolerance=0.02,
    acceleration_scaling=0.3,
    start_positions=None,
):
    """Send a MoveGroup request; return its client and handle for execution/stop tests."""
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint

    client = ActionClient(node, MoveGroup, f'{_prefix(namespace)}/move_action')
    if not client.wait_for_server(timeout_sec=timeout):
        client.destroy()
        raise TimeoutError('MoveGroup action server is unavailable')
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = group
    request.start_state.is_diff = start_positions is None
    if start_positions is not None:
        request.start_state.joint_state.name = list(start_positions)
        request.start_state.joint_state.position = list(start_positions.values())
    request.num_planning_attempts = 3
    request.allowed_planning_time = 5.0
    request.max_velocity_scaling_factor = velocity_scaling
    request.max_acceleration_scaling_factor = acceleration_scaling
    constraints = Constraints()
    for name, value in joints.items():
        joint = JointConstraint()
        joint.joint_name, joint.position, joint.weight = name, float(value), 1.0
        joint.tolerance_above = joint.tolerance_below = joint_tolerance
        constraints.joint_constraints.append(joint)
    request.goal_constraints.append(constraints)
    goal.planning_options.plan_only = plan_only
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=30.0)
    if not send.done() or send.result() is None or not send.result().accepted:
        client.destroy()
        raise RuntimeError('MoveGroup did not accept the goal')
    return client, send.result()


def move_to(node, group, joints, namespace='', timeout=90.0, plan_only=False):
    """Plan/execute a joint goal; return its MoveIt error code (1 = SUCCESS)."""
    client, handle = send_move(node, group, joints, namespace, timeout, plan_only=plan_only)
    try:
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=10.0)
            return None
        result = future.result()
        return result.result.error_code.val if result is not None else None
    finally:
        client.destroy()


def planning_only_and_rejected_goals(node, model, namespace=''):
    """Exercise the existing action without execution, including invalid arm targets."""
    from moveit_msgs.msg import MoveItErrorCodes

    before = joint_positions(node, namespace, settle=0.3)
    assert all(j in before for j in ARM_JOINTS), before
    samples = []
    subscription = node.create_subscription(
        JointState,
        f'{_prefix(namespace)}/joint_states',
        lambda msg: samples.append(dict(zip(msg.name, msg.position))),
        10,
    )
    collision = dict.fromkeys(ARM_JOINTS, 0.0)
    if model == 'so101':
        collision.update(shoulder_lift_joint=-1.5, elbow_flex_joint=-1.57)
    else:
        collision.update(
            shoulder_pan_joint=-1.37,
            shoulder_lift_joint=3.43,
            elbow_flex_joint=-0.82,
            wrist_flex_joint=-0.71,
            wrist_roll_joint=1.5,
        )
    invalid = state_validity(node, {**before, **collision}, namespace)
    assert not invalid.valid and invalid.contacts, 'collision fixture no longer collides'
    outside = {**JOINT_GOAL, 'shoulder_pan_joint': 10.0}
    try:
        # Keep the goal region inside the contact; normal execution tolerances can
        # legitimately admit a nearby collision-free pose.
        for name, target in [('valid', JOINT_GOAL), ('collision', collision), ('bounds', outside)]:
            client, handle = send_move(
                node, 'manipulator', target, namespace, plan_only=True, joint_tolerance=1e-5
            )
            try:
                future = handle.get_result_async()
                rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
                if not future.done():
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
                    raise AssertionError(f'{name}: planning did not finish')
                result = future.result().result
                if name == 'valid' or (
                    name == 'bounds' and result.error_code.val == MoveItErrorCodes.SUCCESS
                ):
                    assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_code
                    assert result.planned_trajectory.joint_trajectory.points
                    assert not result.executed_trajectory.joint_trajectory.points
                    if name == 'bounds':
                        # MoveIt's joint-constraint parser clamps requests beyond the limit.
                        limit = 2.0 if model == 'so100' else 1.91986
                        trajectory = result.planned_trajectory.joint_trajectory
                        index = trajectory.joint_names.index('shoulder_pan_joint')
                        assert all(
                            abs(p.positions[index]) <= limit + 1e-5 for p in trajectory.points
                        )
                        assert abs(trajectory.points[-1].positions[index] - limit) < 0.001
                else:
                    assert result.error_code.val in (
                        MoveItErrorCodes.FAILURE,  # OMPL can return generic failure here.
                        MoveItErrorCodes.PLANNING_FAILED,
                        MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS,
                        MoveItErrorCodes.GOAL_IN_COLLISION,
                    ), (name, result.error_code)
                    assert not result.planned_trajectory.joint_trajectory.points
            finally:
                client.destroy()
        samples.append(joint_positions(node, namespace, settle=0.3))
        assert samples, 'no feedback during planning'
        for sample in samples:
            for joint in ARM_JOINTS:
                assert abs(sample[joint] - before[joint]) < 0.01, (joint, before, sample)
    finally:
        node.destroy_subscription(subscription)


def mock_planning_samples(node):
    """Measure repeated simultaneous-joint plans and inspect their final trajectories."""
    from moveit_msgs.msg import MoveItErrorCodes

    goals = [JOINT_GOAL, {**JOINT_GOAL, 'shoulder_pan_joint': -0.4, 'wrist_roll_joint': 0.4}]
    results = []
    acceleration_excesses = []
    for scaling in (0.1, 0.3, 0.6):
        for goal in goals:
            for _ in range(3):
                start = time.monotonic()
                client, handle = send_move(
                    node,
                    'manipulator',
                    goal,
                    plan_only=True,
                    velocity_scaling=scaling,
                    acceleration_scaling=scaling,
                )
                try:
                    future = handle.get_result_async()
                    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
                    assert future.done() and future.result()
                    result = future.result().result
                    elapsed = time.monotonic() - start
                    assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_code
                    trajectory = result.planned_trajectory.joint_trajectory
                    assert len(trajectory.points) >= 2
                    duration = (
                        trajectory.points[-1].time_from_start.sec
                        + trajectory.points[-1].time_from_start.nanosec * 1e-9
                    )
                    assert duration > 0
                    acceleration_limits = {
                        'shoulder_pan_joint': 48.0,
                        'shoulder_lift_joint': 36.0,
                        'elbow_flex_joint': 56.0,
                        'wrist_flex_joint': 78.0,
                        'wrist_roll_joint': 84.0,
                    }
                    for point in trajectory.points:
                        assert all(abs(v) <= 8.07 * scaling + 0.02 for v in point.velocities)
                        for name, value in zip(trajectory.joint_names, point.accelerations):
                            if abs(value) > acceleration_limits[name] * scaling + 0.1:
                                acceleration_excesses.append((name, value, scaling))
                            assert abs(value) <= acceleration_limits[name] + 0.1, (
                                name,
                                value,
                                scaling,
                                goal,
                            )

                    results.append(
                        (scaling, elapsed, result.planning_time, duration, len(trajectory.points))
                    )
                finally:
                    client.destroy()
    for scaling in (0.1, 0.3, 0.6):
        target = goals[0] if scaling != 0.3 else goals[1]
        client, handle = send_move(
            node, 'manipulator', target, velocity_scaling=scaling, acceleration_scaling=scaling
        )
        try:
            started = time.monotonic()
            future = handle.get_result_async()
            rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
            assert future.done() and future.result()
            assert future.result().result.error_code.val == MoveItErrorCodes.SUCCESS
            measured = joint_positions(node, settle=0.5)
            error = max(abs(measured[j] - target[j]) for j in target)
            assert error < SETTLED_TOLERANCE, (scaling, error)
            print(
                'mock execution',
                scaling,
                'seconds',
                time.monotonic() - started,
                'settled max error',
                error,
                flush=True,
            )
        finally:
            client.destroy()
    print('scaled acceleration excesses:', acceleration_excesses, flush=True)
    print(
        'mock planning samples (scale, wall, planning, trajectory duration, points):',
        results,
        flush=True,
    )


def planning_with_obstacle(node):
    """Measure repeated existing-planner requests with a collision object in the scene."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, MoveItErrorCodes
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive

    scene = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    assert scene.wait_for_service(timeout_sec=15.0)

    def apply(operation):
        obstacle = CollisionObject(id='mock_benchmark_box', operation=operation)
        obstacle.header.frame_id = 'base_link'
        if operation == CollisionObject.ADD:
            obstacle.primitives = [
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.1, 0.1, 0.1])
            ]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = 0.5, 0.25, 0.1
            pose.orientation.w = 1.0
            obstacle.primitive_poses = [pose]
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [obstacle]
        future = scene.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        assert future.done() and future.result() and future.result().success

    try:
        apply(CollisionObject.ADD)
        for target in (JOINT_GOAL, {**JOINT_GOAL, 'shoulder_pan_joint': -0.4}):
            for _ in range(3):
                start = time.monotonic()
                client, handle = send_move(node, 'manipulator', target, plan_only=True)
                try:
                    future = handle.get_result_async()
                    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
                    assert future.done() and future.result()
                    result = future.result().result
                    print(
                        'obstacle plan',
                        result.error_code.val,
                        result.planning_time,
                        time.monotonic() - start,
                        flush=True,
                    )
                    assert result.error_code.val == MoveItErrorCodes.SUCCESS
                    assert result.planned_trajectory.joint_trajectory.points
                finally:
                    client.destroy()
    finally:
        apply(CollisionObject.REMOVE)
        node.destroy_client(scene)


def benchmark_planning(node):
    """Benchmark fixed SO101 mock starts and goals with clear and colliding scenes."""
    import json
    import math
    import platform

    from geometry_msgs.msg import Pose
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import CollisionObject, MoveItErrorCodes
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive

    scene = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
    assert scene.wait_for_service(timeout_sec=15.0)
    assert execute.wait_for_server(timeout_sec=15.0)
    _, ready = named_states(node)['ready']
    assert move_to(node, 'manipulator', ready) == MoveItErrorCodes.SUCCESS
    measured = joint_positions(node, settle=2.0)
    start = {**ready, 'gripper_joint': 0.0}
    assert all(abs(measured[j] - start[j]) < 0.05 for j in ARM_JOINTS)
    goals = {
        'forward': dict(JOINT_GOAL),
        'left': {**JOINT_GOAL, 'shoulder_pan_joint': -0.4, 'wrist_roll_joint': 0.4},
        'self_collision': {
            **dict.fromkeys(ARM_JOINTS, 0.0),
            'shoulder_lift_joint': -1.5,
            'elbow_flex_joint': -1.57,
        },
    }

    def apply_box(add):
        obj = CollisionObject(id='planning_benchmark_box')
        obj.header.frame_id = 'base_link'
        obj.operation = CollisionObject.ADD if add else CollisionObject.REMOVE
        if add:
            obj.primitives = [
                SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.04, 0.04, 0.04])
            ]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = 0.12, 0.06, 0.30
            pose.orientation.w = 1.0
            obj.primitive_poses = [pose]
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.world.collision_objects = [obj]
        future = scene.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        assert future.done() and future.result() and future.result().success

    def result_of(future, timeout):
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        assert future.done() and future.result() is not None, 'benchmark action timed out'
        return future.result()

    moveit_xml = ET.parse(get_package_share_directory('moveit_ros_move_group') + '/package.xml')
    measurements = []
    try:
        apply_box(True)
        assert state_validity(node, start).valid, 'benchmark start is in collision'
        midpoint = {j: (start[j] + goals['forward'][j]) / 2 for j in ARM_JOINTS}
        blocked = state_validity(node, {**start, **midpoint})
        assert not blocked.valid, 'box no longer blocks the direct path to forward'
        assert any(
            'planning_benchmark_box' in (c.contact_body_1, c.contact_body_2)
            for c in blocked.contacts
        ), 'direct path is not blocked by the box'

        for name, goal in goals.items():
            validity = state_validity(node, {**start, **goal})
            assert validity.valid == (name != 'self_collision'), (name, validity.contacts)
            if name == 'self_collision':
                assert validity.contacts, 'failure case must be a collision'
            for trial in range(3):
                wall_start = time.monotonic()
                client, handle = send_move(
                    node,
                    'manipulator',
                    goal,
                    plan_only=True,
                    joint_tolerance=0.00001,
                    start_positions=start,
                )
                try:
                    response = result_of(handle.get_result_async(), 30.0).result
                    elapsed = time.monotonic() - wall_start
                    jt = response.planned_trajectory.joint_trajectory
                    row = {
                        'goal': name,
                        'trial': trial + 1,
                        'code': response.error_code.val,
                        'planning_s': response.planning_time,
                        'request_wall_s': elapsed,
                    }
                    if name == 'self_collision':
                        assert response.error_code.val != MoveItErrorCodes.SUCCESS, row
                        assert not jt.points, row
                    elif response.error_code.val == MoveItErrorCodes.SUCCESS:
                        assert len(jt.points) >= 2
                        row['trajectory_s'] = (
                            jt.points[-1].time_from_start.sec
                            + jt.points[-1].time_from_start.nanosec * 1e-9
                        )
                        row['joint_path_rad'] = sum(
                            math.dist(a.positions, b.positions)
                            for a, b in zip(jt.points, jt.points[1:])
                        )
                        row['waypoints'] = len(jt.points)
                        # Send the measured trajectory through the mock execution action.
                        exec_goal = ExecuteTrajectory.Goal(trajectory=response.planned_trajectory)
                        exec_start = time.monotonic()
                        exec_handle = result_of(execute.send_goal_async(exec_goal), 15.0)
                        assert exec_handle.accepted
                        execution = result_of(exec_handle.get_result_async(), 60.0)
                        row['execution_wall_s'] = time.monotonic() - exec_start
                        row['execution_code'] = execution.result.error_code.val
                        if row['execution_code'] != MoveItErrorCodes.SUCCESS:
                            print('PLANNING_BENCHMARK_TRIAL ' + json.dumps(row), flush=True)
                            raise AssertionError(row)
                        actual = joint_positions(node, settle=0.5)
                        row['settled_max_error_rad'] = max(abs(actual[j] - goal[j]) for j in goal)
                        if row['settled_max_error_rad'] >= SETTLED_TOLERANCE:
                            print('PLANNING_BENCHMARK_TRIAL ' + json.dumps(row), flush=True)
                            raise AssertionError(row)
                        # Reset outside the measured scene so a random return-path failure
                        # does not prevent subsequent fixed-start trials.
                        apply_box(False)
                        try:
                            assert move_to(node, 'manipulator', ready) == MoveItErrorCodes.SUCCESS
                        finally:
                            apply_box(True)
                        actual = joint_positions(node, settle=1.0)
                        assert all(abs(actual[j] - start[j]) < 0.05 for j in ARM_JOINTS), actual
                    measurements.append(row)
                finally:
                    client.destroy()
    finally:
        apply_box(False)
        node.destroy_client(scene)
        execute.destroy()
    param_client = node.create_client(GetParameters, '/move_group/get_parameters')
    try:
        assert param_client.wait_for_service(timeout_sec=10.0)
        future = param_client.call_async(
            GetParameters.Request(names=['robot_description_semantic'])
        )
        semantic = result_of(future, 10.0).values[0].string_value
        camera = 'wrist_camera_mount_link' in semantic
    finally:
        node.destroy_client(param_client)
    print(
        'PLANNING_BENCHMARK '
        + json.dumps(
            {
                'model': 'so101',
                'wrist_camera_urdf': camera,
                'machine': platform.platform(),
                'moveit_version': moveit_xml.getroot().findtext('version'),
                'planner': 'RRTConnect',
                'velocity_scaling': 0.3,
                'acceleration_scaling': 0.3,
                'start_rad': {j: start[j] for j in ARM_JOINTS},
                'scene': '0.04m box at (0.12, 0.06, 0.30)m; blocks direct forward path',
                'goals_rad': goals,
                'gripper_start_rad': start['gripper_joint'],
                'planning_attempts': 3,
                'planning_time_limit_s': 5.0,
                'goal_tolerance_rad': 0.00001,
                'measurements': measurements,
            },
            sort_keys=True,
        ),
        flush=True,
    )
    # Report all trials first, even when a clear goal could not be solved.
    for name in ('forward', 'left'):
        assert any(
            row['goal'] == name and row['code'] == MoveItErrorCodes.SUCCESS for row in measurements
        ), measurements


def reachable_ik_round_trip(node):
    """Solve an FK-generated pose and check the returned solution through FK."""
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionFK, GetPositionIK

    fk = node.create_client(GetPositionFK, '/compute_fk')
    ik = node.create_client(GetPositionIK, '/compute_ik')

    def call(client, request):
        assert client.wait_for_service(timeout_sec=15.0)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
        assert future.done() and future.result() is not None
        return future.result()

    try:
        state = joint_positions(node, settle=0.2)
        state.update(JOINT_GOAL)
        request = GetPositionFK.Request()
        request.header.frame_id = 'base_link'
        request.fk_link_names = ['end_effector_link']
        request.robot_state.joint_state.name = list(state)
        request.robot_state.joint_state.position = list(state.values())
        pose = call(fk, request)
        assert pose.error_code.val == MoveItErrorCodes.SUCCESS and pose.pose_stamped
        query = GetPositionIK.Request()
        query.ik_request.group_name = 'manipulator'
        query.ik_request.ik_link_name = 'end_effector_link'
        query.ik_request.robot_state = request.robot_state
        query.ik_request.pose_stamped = pose.pose_stamped[0]
        query.ik_request.timeout.sec = 1
        solution = call(ik, query)
        assert solution.error_code.val == MoveItErrorCodes.SUCCESS
        request.robot_state = solution.solution
        actual = call(fk, request)
        assert actual.error_code.val == MoveItErrorCodes.SUCCESS
        expected, observed = pose.pose_stamped[0].pose, actual.pose_stamped[0].pose
        distance = (
            sum(
                (getattr(expected.position, k) - getattr(observed.position, k)) ** 2
                for k in ('x', 'y', 'z')
            )
            ** 0.5
        )
        assert distance < 0.001, distance
        dot = abs(
            sum(
                getattr(expected.orientation, k) * getattr(observed.orientation, k)
                for k in ('x', 'y', 'z', 'w')
            )
        )
        assert dot > 0.99999, dot
        # Exercise a nearby alternate seed and validate its returned pose too.
        query.ik_request.robot_state.joint_state.position = [
            value + 0.05 if name == 'shoulder_pan_joint' else value
            for name, value in zip(
                query.ik_request.robot_state.joint_state.name,
                query.ik_request.robot_state.joint_state.position,
            )
        ]
        alternate = call(ik, query)
        assert alternate.error_code.val == MoveItErrorCodes.SUCCESS
        request.robot_state = alternate.solution
        alternate_fk = call(fk, request)
        assert alternate_fk.error_code.val == MoveItErrorCodes.SUCCESS
        actual_pose = alternate_fk.pose_stamped[0].pose
        assert (
            sum(
                (getattr(expected.position, k) - getattr(actual_pose.position, k)) ** 2
                for k in ('x', 'y', 'z')
            )
            ** 0.5
            < 0.001
        )
        assert (
            abs(
                sum(
                    getattr(expected.orientation, k) * getattr(actual_pose.orientation, k)
                    for k in ('x', 'y', 'z', 'w')
                )
            )
            > 0.99999
        )
        # A half-turn at the same position is not the FK pose of the state above.
        orientation = query.ik_request.pose_stamped.pose.orientation
        original = (orientation.x, orientation.y, orientation.z, orientation.w)
        orientation.x, orientation.y, orientation.z, orientation.w = (
            original[3],
            original[2],
            -original[1],
            -original[0],
        )
        # Either no solution, or one that really realizes the requested pose: never a solution
        # that silently misses it.
        half_turn = call(ik, query)
        if half_turn.error_code.val == MoveItErrorCodes.SUCCESS:
            request.robot_state = half_turn.solution
            realized = call(fk, request)
            assert realized.error_code.val == MoveItErrorCodes.SUCCESS
            wanted, got = query.ik_request.pose_stamped.pose, realized.pose_stamped[0].pose
            assert (
                sum(
                    (getattr(wanted.position, k) - getattr(got.position, k)) ** 2
                    for k in ('x', 'y', 'z')
                )
                ** 0.5
                < 0.002
            )
            assert (
                abs(
                    sum(
                        getattr(wanted.orientation, k) * getattr(got.orientation, k)
                        for k in ('x', 'y', 'z', 'w')
                    )
                )
                > 0.995
            )
        else:
            assert half_turn.error_code.val == MoveItErrorCodes.NO_IK_SOLUTION
        orientation.x, orientation.y, orientation.z, orientation.w = original
        query.ik_request.pose_stamped.pose.position.x += 10.0
        assert call(ik, query).error_code.val == MoveItErrorCodes.NO_IK_SOLUTION
    finally:
        node.destroy_client(fk)
        node.destroy_client(ik)


def unavailable_execution_controller(node, namespace=''):
    """Check execution rejection by an inactive controller and recovery after activation."""
    from controller_manager_msgs.srv import SwitchController
    from launch_test_support import controller_states
    from moveit_msgs.msg import MoveItErrorCodes

    client = node.create_client(
        SwitchController, f'{_prefix(namespace)}/controller_manager/switch_controller'
    )
    controller = 'arm_trajectory_controller'

    def switch(active):
        request = SwitchController.Request()
        request.strictness = SwitchController.Request.STRICT
        request.activate_controllers = [controller] if active else []
        request.deactivate_controllers = [] if active else [controller]
        request.timeout.sec = 5
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        assert future.done() and future.result() and future.result().ok, 'controller switch failed'
        expected = 'active' if active else 'inactive'
        states = controller_states(node, {controller: expected}, namespace=namespace, timeout=10.0)
        assert states[controller] == expected, states

    try:
        assert client.wait_for_service(timeout_sec=10.0)
        before = joint_positions(node, namespace, settle=0.3)
        target = {joint: before[joint] for joint in ARM_JOINTS}
        target['shoulder_pan_joint'] += -0.3 if before['shoulder_pan_joint'] > 0 else 0.3
        try:
            switch(False)
            result = move_to(node, 'manipulator', target, namespace)
            assert result == MoveItErrorCodes.CONTROL_FAILED, result
            after = joint_positions(node, namespace, settle=0.3)
            for joint in ARM_JOINTS:
                assert abs(after[joint] - before[joint]) < 0.01, (joint, before, after)
        finally:
            switch(True)
        assert move_to(node, 'manipulator', target, namespace) == MoveItErrorCodes.SUCCESS
    finally:
        node.destroy_client(client)


def interrupted_execution(node, emergency_stop=False, namespace=''):
    """Interrupt an actually moving mock arm and verify it stays stopped after release."""
    from action_msgs.msg import GoalStatus
    from moveit_msgs.msg import MoveItErrorCodes

    before = joint_positions(node, namespace, settle=0.2)
    target = {j: before[j] for j in ARM_JOINTS}
    target['shoulder_pan_joint'] = -0.8 if before['shoulder_pan_joint'] > 0 else 0.8
    client, handle = send_move(node, 'manipulator', target, namespace, velocity_scaling=0.05)
    result = handle.get_result_async()
    latest = {}
    sub = node.create_subscription(
        JointState,
        f'{_prefix(namespace)}/joint_states',
        lambda m: latest.update(zip(m.name, m.position)),
        10,
    )
    try:
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline and not result.done():
            rclpy.spin_once(node, timeout_sec=0.02)
            if (
                abs(
                    latest.get('shoulder_pan_joint', before['shoulder_pan_joint'])
                    - before['shoulder_pan_joint']
                )
                > 0.04
            ):
                break
        assert latest and abs(latest['shoulder_pan_joint'] - before['shoulder_pan_joint']) > 0.04
        assert not result.done(), 'the goal finished before it could be interrupted'
        if emergency_stop:
            set_emergency_stop(node, True, namespace)
        else:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=10.0)
            assert cancel.done() and cancel.result().goals_canceling, 'cancel was rejected'
        rclpy.spin_until_future_complete(node, result, timeout_sec=15.0)
        assert result.done(), 'interrupted MoveGroup goal did not terminate'
        response = result.result()
        expected = (
            MoveItErrorCodes.CONTROL_FAILED if emergency_stop else MoveItErrorCodes.PREEMPTED
        )
        assert response.result.error_code.val == expected, response
        expected_status = (
            GoalStatus.STATUS_ABORTED if emergency_stop else GoalStatus.STATUS_CANCELED
        )
        assert response.status == expected_status, response
        stopped = joint_positions(node, namespace, settle=0.3)
        if emergency_stop:
            set_emergency_stop(node, False, namespace)
        settled = joint_positions(node, namespace, settle=0.5)
        for joint in ARM_JOINTS:
            assert abs(settled[joint] - stopped[joint]) < 0.01, (joint, stopped, settled)
    finally:
        if emergency_stop:
            set_emergency_stop(node, False, namespace)
        if not result.done():
            handle.cancel_goal_async()
        node.destroy_subscription(sub)
        client.destroy()
    # A new request must still work after interruption.
    assert move_to(node, 'manipulator', {j: before[j] for j in ARM_JOINTS}, namespace) == 1


def pose_goal_is_planned_and_executed(node, namespace=''):
    """
    Plan and execute a reachable pose goal and check the settled end-effector pose.

    FK of a reachable joint state -> a MoveGroup pose goal (5 mm / 0.1 rad) -> planned,
    executed, and the settled end effector is close to it. What the KDL solver could not do.
    """
    import math

    from geometry_msgs.msg import Pose
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import (
        BoundingVolume,
        Constraints,
        OrientationConstraint,
        PositionConstraint,
    )
    from moveit_msgs.srv import GetPositionFK
    from rclpy.action import ActionClient
    from shape_msgs.msg import SolidPrimitive

    prefix = _prefix(namespace)
    fk = node.create_client(GetPositionFK, f'{prefix}/compute_fk')
    assert fk.wait_for_service(timeout_sec=15.0)

    def end_effector(joints):
        request = GetPositionFK.Request()
        request.header.frame_id = 'base_link'
        request.fk_link_names = ['end_effector_link']
        request.robot_state.joint_state.name = list(joints)
        request.robot_state.joint_state.position = list(joints.values())
        future = fk.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
        assert future.result().error_code.val == 1
        return future.result().pose_stamped[0].pose

    before = joint_positions(node, namespace, settle=0.2)
    target = end_effector({**before, **JOINT_GOAL})
    constraints = Constraints()
    position = PositionConstraint()
    position.header.frame_id = 'base_link'
    position.link_name = 'end_effector_link'
    region = BoundingVolume()
    region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005]))
    region.primitive_poses.append(Pose(position=target.position, orientation=target.orientation))
    position.constraint_region = region
    position.weight = 1.0
    constraints.position_constraints.append(position)
    orientation = OrientationConstraint()
    orientation.header.frame_id = 'base_link'
    orientation.link_name = 'end_effector_link'
    orientation.orientation = target.orientation
    orientation.absolute_x_axis_tolerance = orientation.absolute_y_axis_tolerance = 0.1
    orientation.absolute_z_axis_tolerance = 0.1
    orientation.weight = 1.0
    constraints.orientation_constraints.append(orientation)

    goal = MoveGroup.Goal()
    goal.request.group_name = 'manipulator'
    goal.request.num_planning_attempts = 5
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = goal.request.max_acceleration_scaling_factor = 0.5
    goal.request.goal_constraints.append(constraints)
    client = ActionClient(node, MoveGroup, f'{prefix}/move_action')
    try:
        assert client.wait_for_server(timeout_sec=30.0)
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        handle = future.result()
        assert handle.accepted
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result, timeout_sec=60.0)
        assert result.result().result.error_code.val == 1
    finally:
        client.destroy()
    reached = end_effector({**joint_positions(node, namespace, settle=2.5)})
    distance = math.dist(
        (reached.position.x, reached.position.y, reached.position.z),
        (target.position.x, target.position.y, target.position.z),
    )
    assert distance < 0.02, distance
    # Leave the arm where this test found it, so later tests start from the same pose.
    assert move_to(node, 'manipulator', {j: before[j] for j in ARM_JOINTS}, namespace) == 1
