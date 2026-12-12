#!/usr/bin/env python3
"""
Launch MoveIt planning and RViz against the arm's control stack.

MoveIt move_group + RViz for so100/so101. Plans against whatever is publishing joint_states and
executes through so_arm_control's controllers. Run it next to a control stack that was started
in the matching controller mode (`controller_mode:=moveit`, or `servo` with servo:=true) -
so_arm_bringup's follower.launch.py does that for `moveit` - or pass launch_control:=true to bring
that stack up too (the only way to get Servo with a control stack). Nothing here changes the mode
of a running stack.

namespace:=leader mirrors so_arm_bringup's leader.launch.py convention: every node is pushed into
/leader and tf frames carry the "leader/" prefix. MoveIt's model has no prefix option, so the
prefix is baked into the URDF/SRDF link names here to match robot_state_publisher's frame_prefix.
"""

import subprocess
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import FindExecutable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
import yaml


def prefix_links(xml: str, prefix: str) -> str:
    """Prefix link references using XML attributes, leaving joint/group names alone."""
    if not prefix:
        return xml
    root = ET.fromstring(xml)
    for element in root.iter():
        if element.tag == 'link' and 'name' in element.attrib:
            element.set('name', prefix + element.get('name'))
        for attribute in ('link', 'link1', 'link2', 'base_link', 'tip_link', 'parent_link'):
            if attribute in element.attrib:
                element.set(attribute, prefix + element.get(attribute))
    return ET.tostring(root, encoding='unicode')


def build_srdf(urdf: str, extras: str, model: str, six_dof: bool) -> str:
    """Build groups, named states and one collision matrix for the selected URDF."""
    from so_arm_control.utilities.self_collision_checker import SelfCollisionChecker

    robot = ET.fromstring(urdf)
    links = {element.get('name') for element in robot.findall('link')}
    pgripper = 'gripper_pinion_link' in links
    checker = SelfCollisionChecker(urdf)
    checked = {frozenset(pair) for pair in checker.checked_pairs}
    root = ET.Element('robot', name=model)
    group = ET.SubElement(root, 'group', name='manipulator')
    ET.SubElement(group, 'chain', base_link='base_link', tip_link='end_effector_link')

    # Start with exactly the pairs omitted by the runtime collision checker.
    exclusions = {}
    collision_links = sorted(checker._link_models)
    for index, first in enumerate(collision_links):
        for second in collision_links[index + 1:]:  # fmt: skip
            pair = frozenset((first, second))
            if pair not in checked:
                exclusions[pair] = (first, second, 'Default')

    for element in ET.fromstring(f'<extras>{extras}</extras>'):
        if element.tag == 'disable_collisions':
            first, second = element.get('link1'), element.get('link2')
            # Old wrist exceptions do not apply to the replacement wrist.
            if {first, second} <= links and not (six_dof and 'wrist_link' in (first, second)):
                exclusions[frozenset((first, second))] = (
                    first,
                    second,
                    element.get('reason', 'Default'),
                )
        else:
            if six_dof and element.tag == 'group_state' and element.get('group') == 'manipulator':
                ET.SubElement(element, 'joint', name='wrist_yaw_joint', value='0')
            if pgripper and element.tag == 'group_state' and element.get('group') == 'gripper':
                # The stock values describe the claw. The pinion is open at its lower limit and
                # closed at its upper one, as set by the URDF.
                limit = robot.find("joint[@name='gripper_joint']/limit")
                value = limit.get('lower') if element.get('name') == 'open' else limit.get('upper')
                for joint in element.findall('joint'):
                    joint.set('value', value)
            root.append(element)

    # Audited camera/bracket clearance is >=1.11 mm: never contact, but below
    # Servo's 10 mm proximity threshold. Keep all other moving wrist pairs checked.
    camera_pair = ('wrist_yaw_link', 'wrist_camera_mount_link')
    if six_dof and set(camera_pair) <= links:
        exclusions[frozenset(camera_pair)] = (*camera_pair, 'Never')

    # MoveIt treats adjacent mesh overlap as contact. Prefer this explicit reason
    # and emit each unordered pair once, including fixed frame joints.
    for joint in robot.findall('joint'):
        parent, child = joint.find('parent'), joint.find('child')
        if parent is not None and child is not None:
            first, second = parent.get('link'), child.get('link')
            exclusions[frozenset((first, second))] = (first, second, 'Adjacent')
    for first, second, reason in exclusions.values():
        ET.SubElement(root, 'disable_collisions', link1=first, link2=second, reason=reason)
    return ET.tostring(root, encoding='unicode')


def _load_yaml(path):
    with open(path) as stream:
        return yaml.safe_load(stream)


def launch_setup(context):
    model = LaunchConfiguration('model').perform(context)
    six_dof = LaunchConfiguration('6dof').perform(context) == 'true'
    if six_dof and model != 'so101':
        raise ValueError('6dof is supported only for so101')
    pgripper = LaunchConfiguration('pgripper').perform(context) == 'true'
    if pgripper and model != 'so101':
        raise ValueError('pgripper is supported only for so101')
    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/')
    # TF frame IDs do not inherit a node's ROS namespace.
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context).strip() or (
        f'{namespace}/' if namespace else ''
    )
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    wrist_camera_urdf = LaunchConfiguration('wrist_camera_urdf').perform(context)

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    pkg_moveit = FindPackageShare('so_arm_moveit').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # The ros2_control hardware type is irrelevant to MoveIt (it only reads kinematics/limits),
    # so mock_components avoids needing a MuJoCo model path.
    with open(f'{pkg_desc}/config/urdf_config.yaml') as config_file:
        urdf_args = yaml.safe_load(config_file)
    if six_dof:
        for joint, default in [('wrist_roll', 6), ('gripper', 7)]:
            urdf_args[f'{joint}_motor_id'] = urdf_args.get(f'{joint}_6dof_motor_id', default)
    urdf_args['ros2_control_hardware_type'] = 'mock_components'
    if model == 'so101':
        urdf_args.update(
            {'wrist_camera_urdf': wrist_camera_urdf, '6dof': six_dof, 'pgripper': pgripper}
        )
        if pgripper:
            # The stock claw range does not describe the pinion: use the module's own range.
            urdf_args.pop('gripper_lower', None)
            urdf_args.pop('gripper_upper', None)
    command = [
        xacro,
        f'{pkg_desc}/urdf/{model}/{model}.urdf.xacro',
        *[
            f'{key}:={str(value).lower() if isinstance(value, bool) else value}'
            for key, value in urdf_args.items()
        ],
    ]
    urdf = subprocess.run(command, capture_output=True, text=True, check=True).stdout
    robot_description = {'robot_description': prefix_links(urdf, frame_prefix)}

    with open(f'{pkg_moveit}/config/{model}_srdf_extras.xml') as stream:
        srdf = build_srdf(urdf, stream.read(), model, six_dof)
    robot_description_semantic = {'robot_description_semantic': prefix_links(srdf, frame_prefix)}

    cfg = f'{pkg_moveit}/config'
    # so_arm_control's controller modes: `moveit` plans+executes, `servo` streams (servo:=true).
    mode = (
        'servo'
        if LaunchConfiguration('servo').perform(context).lower() in ('true', '1')
        else 'moveit'
    )
    solver = LaunchConfiguration('kinematics_solver').perform(context)
    kinematics = {'robot_description_kinematics': _load_yaml(f'{cfg}/kinematics_{solver}.yaml')}
    if six_dof and solver == 'pick_ik':
        kinematics['robot_description_kinematics']['manipulator']['rotation_scale'] = 1.0
    planning_limits = _load_yaml(f'{cfg}/joint_limits.yaml')
    if six_dof:
        joints = planning_limits['joint_limits']
        joints['wrist_yaw_joint'] = dict(joints['wrist_roll_joint'])
        # Provisional commissioning cap for the heavier wrist, not a measured fit.
        for name, joint in joints.items():
            if name != 'gripper_joint':
                joint['max_acceleration'] = min(joint['max_acceleration'], 20.0)
    limits = {'robot_description_planning': planning_limits}
    controllers = _load_yaml(f'{cfg}/moveit_controllers.yaml')
    if six_dof:
        names = controllers['moveit_simple_controller_manager']['arm_trajectory_controller'][
            'joints'
        ]
        names.insert(names.index('wrist_roll_joint'), 'wrist_yaw_joint')
    pipelines = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': _load_yaml(f'{cfg}/ompl_planning.yaml'),
    }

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
    # Use launch_ros namespace composition so RViz also follows an enclosing group.
    ns = make_namespace_absolute(
        prefix_namespace(context.launch_configurations.get('ros_namespace', ''), namespace)
    ).strip('/')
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
                    f'/{ns}/display_planned_path'
                )
    with tempfile.NamedTemporaryFile(
        'w', suffix='.rviz', prefix='so_arm_moveit_', delete=False
    ) as f:
        yaml.safe_dump(rviz_cfg, f)

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        condition=IfCondition(LaunchConfiguration('move_group')),
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics,
            limits,
            pipelines,
            controllers,
            {
                'publish_robot_description_semantic': True,
                'publish_planning_scene': True,
                'publish_geometry_updates': True,
                'publish_state_updates': True,
                'publish_transforms_updates': True,
            },
            {'use_sim_time': use_sim_time},
        ],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', f.name],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics,
            limits,
            pipelines,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(f'{pkg_ctrl}/launch/control.launch.py'),
        launch_arguments={
            'model': model,
            '6dof': str(six_dof).lower(),
            'pgripper': str(pgripper).lower(),
            'allow_unverified_hardware': LaunchConfiguration('allow_unverified_hardware').perform(
                context
            ),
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
        package='moveit_servo',
        executable='servo_node',
        output='screen',
        parameters=[
            {'moveit_servo': _load_yaml(f'{cfg}/servo.yaml')},
            # Read by the acceleration-limiting smoothing filter.
            {'update_period': 0.02, 'planning_group_name': 'manipulator'},
            robot_description,
            robot_description_semantic,
            kinematics,
            limits,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('servo')),
    )

    nodes = [move_group, rviz, servo_node]
    if LaunchConfiguration('leader_servo').perform(context).lower() in ('true', '1'):
        if mode != 'servo':
            raise ValueError('leader_servo:=true needs servo:=true')
        # The arm tracks /leader/joint_states through Servo. It publishes into the void (and its
        # gripper action isn't ready) until Servo and the controllers are up, which is harmless:
        # Servo drops commands before it is initialised.
        nodes.append(
            Node(
                package='so_arm_moveit',
                executable='leader_servo_node',
                name='leader_servo_node',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )

    # control.launch.py pushes the namespace itself (it inherits our `namespace` config), so it
    # is deliberately outside the namespace group - wrapping it too would double it to /ns/ns.
    return [control, GroupAction([PushRosNamespace(namespace), *nodes])]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('model', default_value='so101', choices=['so100', 'so101']),
            DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'pgripper',
                default_value='false',
                choices=['true', 'false'],
                description='SO101 only: use the Norma Core ElRobot parallel gripper',
            ),
            DeclareLaunchArgument(
                'allow_unverified_hardware',
                default_value='false',
                choices=['true', 'false'],
                description='launch_control only: allow pgripper on real hardware (temp. gate)',
            ),
            DeclareLaunchArgument(
                'namespace', default_value='', description='ROS namespace for this arm'
            ),
            DeclareLaunchArgument(
                'frame_prefix',
                default_value='',
                description='tf frame prefix; empty = "<namespace>/" or none',
            ),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('rviz', default_value='false'),
            DeclareLaunchArgument(
                'move_group',
                default_value='true',
                description='false: start only what was asked for (RViz), not move_group; '
                "so_arm_bringup's viz.launch.py uses this",
            ),
            DeclareLaunchArgument(
                'launch_control',
                default_value='false',
                description='Also launch so_arm_control control.launch.py',
            ),
            DeclareLaunchArgument(
                'servo',
                default_value='false',
                description='Run MoveIt Servo (streams to forward_position_controller) '
                'instead of planned execution',
            ),
            DeclareLaunchArgument(
                'leader_servo',
                default_value='false',
                description='Also start leader_servo_node: the arm tracks /leader/joint_states '
                'through Servo (needs servo:=true)',
            ),
            DeclareLaunchArgument('wrist_camera_urdf', default_value='true'),
            DeclareLaunchArgument(
                'kinematics_solver',
                default_value='pick_ik',
                choices=['pick_ik', 'kdl'],
                description='IK solver for pose goals; kdl is the fallback',
            ),
            DeclareLaunchArgument(
                'use_mock',
                default_value='',
                description='launch_control only: STS driver mock mode',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
