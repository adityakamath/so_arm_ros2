#!/usr/bin/env python3
"""MoveIt move_group + RViz for so100/so101. Plans against whatever is publishing joint_states and
executes through so_arm_control's so_arm_controller. Run it alone next to a control launch, or pass
launch_control:=true to bring that up too.

namespace:=leader mirrors so_arm_bringup's leader_follower convention: every node is pushed into
/leader and tf frames carry the "leader/" prefix. MoveIt's model has no prefix option, so the
prefix is baked into the URDF/SRDF link names here to match robot_state_publisher's frame_prefix.
"""

import re
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from so_arm_control.so_arm_utils.namespacing import (
    in_namespace, namespace_arg, resolve_frame_prefix,
)
from so_arm_control.so_arm_utils.robot_description import urdf_xacro_cmd

# URDF: <link name=, <parent link=, <child link=; SRDF: link1/link2/base_link/tip_link/parent_link.
_LINK_ATTR = re.compile(
    r'(<link\s+name="|<parent\s+link="|<child\s+link="|\b(?:link1|link2|base_link|tip_link'
    r'|parent_link)=")([^"]+)"')


def prefix_links(xml: str, prefix: str) -> str:
    """Prepend `prefix` to every link name in a URDF or SRDF string (joint names are untouched)."""
    return _LINK_ATTR.sub(lambda m: f'{m.group(1)}{prefix}{m.group(2)}"', xml) if prefix else xml


_SRDF_BASE = """<?xml version="1.0" encoding="UTF-8" ?>
<robot name="{model}">
  <group name="manipulator">
    <chain base_link="base_link" tip_link="end_effector_link" />
  </group>
{disable_collisions}</robot>
"""


def collision_srdf(urdf: str, model: str) -> str:
    """The SRDF's manipulator group and <disable_collisions> entries, generated from this URDF by
    so_arm_control's SelfCollisionChecker so they always match the runtime checker and whichever
    URDF variant (wrist camera, gripper, extra joint) is launched. Every link pair the checker
    does not check at runtime (adjacent, or never in contact) is disabled; the rest stay enabled."""
    # Imported here: python-fcl is only needed to build the SRDF, not by this file's other helpers.
    from so_arm_control.so_arm_utils.self_collision_checker import SelfCollisionChecker

    checker = SelfCollisionChecker(urdf)
    # Linked (parent, child) pairs, matching the checker's own adjacency test.
    adjacent = {frozenset((j['parent'], j['child'])) for j in checker._joints.values()}
    links = sorted(checker._link_models)
    # Both orderings, since checked_pairs' tuple order isn't guaranteed to match sorted order.
    checked = {pair for a, b in checker.checked_pairs for pair in ((a, b), (b, a))}
    lines = ''.join(
        f'  <disable_collisions link1="{a}" link2="{b}" '
        f'reason="{"Adjacent" if frozenset((a, b)) in adjacent else "Default"}" />\n'
        for i, a in enumerate(links) for b in links[i + 1:] if (a, b) not in checked)
    return _SRDF_BASE.format(model=model, disable_collisions=lines)


def merge_srdf(base_srdf: str, extras: str) -> str:
    """Insert the extras fragment into the generated SRDF, before </robot>."""
    return base_srdf.replace('</robot>', f'{extras}</robot>')


def adjacent_pairs(urdf: str) -> str:
    """<disable_collisions> for every joint's parent/child link pair. collision_srdf leaves some
    adjacent pairs enabled because its runtime checker tolerates small overlaps;
    MoveIt's FCL does not, and reports them as start-state contacts."""
    joints = ET.fromstring(urdf).iter('joint')
    return ''.join(
        f'  <disable_collisions link1="{j.find("parent").get("link")}" '
        f'link2="{j.find("child").get("link")}" reason="Adjacent" />\n'
        for j in joints if j.find('parent') is not None and j.find('child') is not None)


def drop_unknown_links(srdf: str, urdf: str) -> str:
    """Remove <disable_collisions> naming links absent from the URDF (e.g. the wrist camera's
    when wrist_camera_urdf:=false), which MoveIt would otherwise warn about."""
    known = {link.get('name') for link in ET.fromstring(urdf).iter('link')}

    def keep(match):
        return match.group(0) if {match.group(1), match.group(2)} <= known else ''
    return re.sub(r'[ \t]*<disable_collisions link1="([^"]+)" link2="([^"]+)"[^>]*/>\n?', keep, srdf)


def _load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def controller_transition(states, modes, target):
    """The active-set delta, or None until the mode can be switched to: its own controllers must be
    configured, and the always-active ones (the broadcasters, and the chained sag_compensator the
    motion controllers write to) must be active, or the controller manager rejects the switch."""
    wanted = set(modes['modes'][target])
    always = set(modes.get('always', []))
    if any(states.get(name) not in ('active', 'inactive') for name in wanted) \
            or any(states.get(name) != 'active' for name in always):
        return None
    motion = {name for names in modes['modes'].values() for name in names}
    active = {name for name, state in states.items() if state == 'active'}
    return sorted(wanted - active), sorted((motion - wanted) & active)


def switch_controller_mode(manager, modes, target, timeout=20.0, discover=None):
    """Wait for configured controllers, switch strictly, and verify the resulting mode. `discover`
    caps how long to wait for the controller manager to appear (None: the whole timeout), so a
    stack that is already gone is given up on quickly."""
    import rclpy
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from rclpy.context import Context
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    context = Context()
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('so_arm_moveit_switch', context=context, use_global_arguments=False)
    executor = SingleThreadedExecutor(context=context)
    deadline = time.monotonic() + timeout
    clients = {}

    def call(service_type, name, request):
        if name not in clients:
            clients[name] = node.create_client(service_type, f'{manager}/{name}')
        client = clients[name]
        remaining = max(0.0, deadline - time.monotonic())
        wait = remaining if discover is None else min(discover, remaining)
        if remaining <= 0 or not client.wait_for_service(timeout_sec=wait):
            raise TimeoutError(f'{manager}/{name} is unavailable')
        # A request sent right after the service is discovered can be lost (the server has not
        # matched the client's response reader yet). Listing is harmless to repeat, so it is asked
        # again every 2 s; the switch itself is sent once.
        per_attempt = 2.0 if service_type is ListControllers else None
        while True:
            future = client.call_async(request)
            remaining = max(0.0, deadline - time.monotonic())
            rclpy.spin_until_future_complete(
                node, future, executor=executor,
                timeout_sec=remaining if per_attempt is None else min(per_attempt, remaining))
            if future.done():
                break
            future.cancel()
            if per_attempt is None or time.monotonic() >= deadline:
                raise TimeoutError(f'{manager}/{name} did not respond')
            # Ask through a fresh client: new endpoints, in case the old pair never matched.
            node.destroy_client(client)
            client = clients[name] = node.create_client(service_type, f'{manager}/{name}')
            client.wait_for_service(timeout_sec=max(0.0, min(1.0, deadline - time.monotonic())))
        response = future.result()
        if response is None:
            raise RuntimeError(f'{manager}/{name} returned no response')
        return response

    def states():
        response = call(ListControllers, 'list_controllers', ListControllers.Request())
        return {c.name: c.state for c in response.controller}

    try:
        current = states()
        transition = controller_transition(current, modes, target)
        while transition is None and time.monotonic() < deadline:
            rclpy.spin_once(node, executor=executor,
                           timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
            current = states()
            transition = controller_transition(current, modes, target)
        if transition is None:
            raise TimeoutError(f'controllers for mode {target!r} are not ready: {current}')
        activate, deactivate = transition
        if activate or deactivate:
            request = SwitchController.Request()
            request.activate_controllers = activate
            request.deactivate_controllers = deactivate
            request.strictness = SwitchController.Request.STRICT
            request.timeout = Duration(seconds=max(0.01, min(5.0, deadline - time.monotonic()))).to_msg()
            response = call(SwitchController, 'switch_controller', request)
            if not response.ok:
                raise RuntimeError(f'{manager} rejected controller mode {target!r}')
        current = states()
        if controller_transition(current, modes, target) != ([], []):
            raise RuntimeError(f'controller mode {target!r} is not active: {current}')
    finally:
        for client in clients.values():
            node.destroy_client(client)
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


def launch_setup(context):
    model = LaunchConfiguration('model').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    frame_prefix = resolve_frame_prefix(
        namespace, LaunchConfiguration('frame_prefix').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    wrist_camera_urdf = LaunchConfiguration('wrist_camera_urdf').perform(context)

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    pkg_moveit = FindPackageShare('so_arm_moveit').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # The ros2_control hardware type is irrelevant to MoveIt (it only reads kinematics/limits),
    # so mock_components avoids needing a MuJoCo model path.
    cmd = urdf_xacro_cmd(xacro, pkg_desc, pkg_ctrl, model, hardware_type='mock_components',
                         wrist_camera_urdf=wrist_camera_urdf)
    urdf = subprocess.run(cmd.split(), capture_output=True, text=True, check=True).stdout
    robot_description = {'robot_description': prefix_links(urdf, frame_prefix)}

    with open(f'{pkg_moveit}/config/{model}_srdf_extras.xml') as g:
        srdf = drop_unknown_links(
            merge_srdf(collision_srdf(urdf, model),
                       g.read() + adjacent_pairs(urdf)), urdf)
    robot_description_semantic = {'robot_description_semantic': prefix_links(srdf, frame_prefix)}

    cfg = f'{pkg_moveit}/config'
    # so_arm_control's controller modes: `moveit` plans+executes, `servo` streams (servo:=true).
    mode = 'servo' if LaunchConfiguration('servo').perform(context).lower() in ('true', '1') \
        else 'moveit'
    solver = LaunchConfiguration('kinematics_solver').perform(context)
    kinematics = {'robot_description_kinematics': _load_yaml(f'{cfg}/kinematics_{solver}.yaml')}
    limits = {'robot_description_planning': _load_yaml(f'{cfg}/joint_limits.yaml')}
    pipelines = {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
                 'ompl': _load_yaml(f'{cfg}/ompl_planning.yaml')}

    # RViz needs the (possibly prefixed) root frame as its fixed/target frame.
    rviz_cfg = _load_yaml(f'{pkg_moveit}/rviz/moveit.rviz')
    root = f'{frame_prefix}base_link'
    rviz_cfg['Visualization Manager']['Global Options']['Fixed Frame'] = root
    rviz_cfg['Visualization Manager']['Views']['Current']['Target Frame'] = root
    # MoveIt's RViz plugin builds every move_group service/action name (and its interactive
    # marker topic) as append(<Move Group Namespace>, name), and an empty namespace gives an
    # absolute "/name" - so running the RViz node inside /ns is not enough: the panel would look
    # for /move_action and /query_planner_interface and find no planner list. Setting the
    # property makes it use /ns/... The node itself stays in /ns because the plugin's other
    # names are relative (e.g. its planning_scene publisher) and only land on /ns/... from there.
    # tf needs nothing: it is the global /tf, and arms are told apart by the frame prefix.
    ns = namespace.strip().strip('/')
    if ns:
        for display in rviz_cfg['Visualization Manager']['Displays']:
            if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
                display['Move Group Namespace'] = f'/{ns}'
                # Two more topic properties default to absolute names (/monitored_planning_scene,
                # /display_planned_path): without these RViz never sees the arm's state change,
                # so its model stays frozen while the arm actually moves, and planned paths are
                # never animated.
                display['Planning Scene Topic'] = f'/{ns}/monitored_planning_scene'
                display.setdefault('Planned Path', {})['Trajectory Topic'] = (
                    f'/{ns}/display_planned_path')
    with tempfile.NamedTemporaryFile(
            'w', suffix='.rviz', prefix='so_arm_moveit_', delete=False) as f:
        yaml.safe_dump(rviz_cfg, f)

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[
            robot_description, robot_description_semantic, kinematics, limits, pipelines,
            _load_yaml(f'{cfg}/moveit_controllers.yaml'),
            {'publish_robot_description_semantic': True,
             'publish_planning_scene': True, 'publish_geometry_updates': True,
             'publish_state_updates': True, 'publish_transforms_updates': True},
            {'use_sim_time': use_sim_time},
        ],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', output='log', arguments=['-d', f.name],
        parameters=[robot_description, robot_description_semantic, kinematics, limits,
                    pipelines, {'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(f'{pkg_ctrl}/launch/control.launch.py'),
        launch_arguments={
            'model': model,
            'use_sim_time': str(use_sim_time).lower(),
            'use_mock': LaunchConfiguration('use_mock').perform(context),
            'wrist_camera_urdf': wrist_camera_urdf,
            'frame_prefix': frame_prefix,
            'namespace': namespace,
            'controller_mode': mode,
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_control')),
    )
    servo_node = Node(
        package='moveit_servo', executable='servo_node', output='screen',
        parameters=[
            {'moveit_servo': _load_yaml(f'{cfg}/servo.yaml')},
            # Read by the acceleration-limiting smoothing filter.
            {'update_period': 0.02, 'planning_group_name': 'manipulator'},
            robot_description, robot_description_semantic, kinematics, limits,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('servo')),
    )

    # An already-running control stack is put into this launch's controller mode, and back to the
    # default (teleop) on exit, per so_arm_control's controller_modes.yaml. With launch_control
    # the stack is started in the right mode and goes down with us, so there is nothing to switch;
    # likewise switch_controllers:=false for a caller (so_arm_bringup's moveit.launch.py) that
    # started the stack in this launch's mode itself.
    switching = []
    if LaunchConfiguration('switch_controllers').perform(context).lower() in ('true', '1') \
            and LaunchConfiguration('launch_control').perform(context).lower() not in ('true', '1'):
        modes = _load_yaml(f'{pkg_ctrl}/config/controller_modes.yaml')
        manager = f"/{namespace.strip('/')}/controller_manager".replace('//', '/')

        def switch_to(target, restoring=False):
            try:
                switch_controller_mode(
                    manager, modes, target, timeout=20.0 if restoring else 60.0,
                    discover=3.0 if restoring else None)
            except (RuntimeError, TimeoutError) as exc:
                if not restoring:
                    raise RuntimeError(f'Cannot start MoveIt in controller mode {target!r}: {exc}') from exc
                print(f'[so_arm_moveit] could not restore controller mode {target!r}: {exc}')

        switching = [
            RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: switch_to(
                modes['default_mode'], restoring=True))),
            OpaqueFunction(function=lambda ctx: switch_to(mode)),
        ]

    # A critical node exiting must also shut down this launch, which runs the restoration
    # handler when control is external. This avoids leaving its controllers claimed after a crash.
    lifetime = [RegisterEventHandler(OnProcessExit(
        target_action=move_group,
        on_exit=[EmitEvent(event=Shutdown(reason='move_group exited'))]))]
    if mode == 'servo':
        lifetime.append(RegisterEventHandler(OnProcessExit(
            target_action=servo_node,
            on_exit=[EmitEvent(event=Shutdown(reason='MoveIt Servo exited'))])))

    # control.launch.py pushes the namespace itself (it inherits our `namespace` config), so it
    # is deliberately outside in_namespace - wrapping it too would double it to /ns/ns.
    return [control, *switching, *lifetime,
            *in_namespace(namespace, [move_group, rviz, servo_node])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='so101', choices=['so100', 'so101']),
        namespace_arg(),
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='tf frame prefix; empty = "<namespace>/" or none'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('launch_control', default_value='false',
                              description='Also launch so_arm_control control.launch.py'),
        DeclareLaunchArgument('switch_controllers', default_value='true',
                              description='Switch an already-running control stack into this '
                                          "launch's controller mode (and back on exit); false "
                                          'when the caller started it in that mode already'),
        DeclareLaunchArgument('servo', default_value='false',
                              description='Run MoveIt Servo (streams to forward_position_controller) '
                                          'instead of planned execution'),
        DeclareLaunchArgument('wrist_camera_urdf', default_value='true'),
        DeclareLaunchArgument('kinematics_solver', default_value='pick_ik',
                              choices=['pick_ik', 'kdl'],
                              description='IK solver for pose goals; kdl is the fallback'),
        DeclareLaunchArgument('use_mock', default_value='',
                              description='launch_control only: STS driver mock mode'),
        OpaqueFunction(function=launch_setup),
    ])
