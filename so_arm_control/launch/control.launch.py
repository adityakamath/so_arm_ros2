#!/usr/bin/env python3
"""
Start the SO-ARM description, hardware interface and selected controllers.

Robot geometry and hardware parameters come from xacro. This launch file supplies its
arguments, configures the controllers and sequences their startup. Teleop, recording, cameras
and MoveIt are composed by so_arm_bringup.
"""

from functools import partial
import subprocess
import tempfile
import xml.etree.ElementTree as ElementTree

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
from so_arm_control.utilities import joint_names_for_variant, VALID_MODELS
import yaml

# Order of the stiffness coefficients in droop_compensator.yaml.
DROOP_JOINTS = ('shoulder_lift', 'elbow_flex', 'wrist_flex')


def _continue_startup(event, context, *, next_spawner=None):
    """Advance only after a controller spawner succeeds; stop on startup failure."""
    if event.returncode == 0:
        return [next_spawner] if next_spawner is not None else []

    return [
        EmitEvent(
            event=Shutdown(
                reason=f'Controller spawner failed with exit code {event.returncode}',
            )
        )
    ]


# Temporary gate (see so101_roadmap.md): remove it once the pgripper's pinion range is calibrated.
PGRIPPER_REAL_HARDWARE = (
    'pgripper is blocked on real hardware: its pinion range is not calibrated against the servo, '
    'so the jaws could be driven into a stop. Calibrate it (so_arm_description README, "Optional '
    'SO101 parallel gripper") or pass allow_unverified_hardware:=true at your own risk.'
)


def launch_setup(context):
    # Resolve launch options once. An empty use_mock/serial_port keeps the YAML value.
    model = LaunchConfiguration('model').perform(context)
    six_dof = LaunchConfiguration('6dof').perform(context) == 'true'
    if six_dof and model != 'so101':
        raise ValueError('6dof is supported only for so101')
    pgripper = LaunchConfiguration('pgripper').perform(context) == 'true'
    if pgripper and model != 'so101':
        raise ValueError('pgripper is supported only for so101')

    hardware_type = LaunchConfiguration('ros2_control_hardware_type').perform(context)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    use_mock = LaunchConfiguration('use_mock').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    wrist_camera = LaunchConfiguration('wrist_camera_urdf').perform(context)
    mujoco_headless = LaunchConfiguration('mujoco_headless').perform(context)
    mujoco_arena = LaunchConfiguration('mujoco_arena').perform(context) == 'true'

    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/')
    frame_prefix = LaunchConfiguration('frame_prefix').perform(context).strip()
    if not frame_prefix and namespace:
        # ROS namespaces do not prefix TF frame IDs.
        frame_prefix = f'{namespace}/'

    # Event callbacks do not retain PushRosNamespace's visit context. Give spawners
    # absolute names, including any parent namespace (e.g. a pushed /leader).
    ros_namespace = make_namespace_absolute(
        prefix_namespace(context.launch_configurations.get('ros_namespace', ''), namespace)
    )
    controller_manager_name = f'{ros_namespace.rstrip("/")}/controller_manager'
    stop_service = f'{ros_namespace.rstrip("/")}/emergency_stop'

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # Load each source configuration once. Only the in-memory controller copy changes.
    with open(f'{pkg_desc}/config/urdf_config.yaml') as stream:
        urdf_args = yaml.safe_load(stream)
    with open(f'{pkg_ctrl}/config/control.yaml') as stream:
        controllers = yaml.safe_load(stream)
    with open(f'{pkg_ctrl}/config/droop_compensator.yaml') as stream:
        droop_profiles = yaml.safe_load(stream)[model]
    with open(f'{pkg_ctrl}/config/controller_modes.yaml') as stream:
        modes = yaml.safe_load(stream)
    with open(f'{pkg_ctrl}/config/joint_trajectory_bridge.yaml') as stream:
        bridge_params = yaml.safe_load(stream)['/**/joint_trajectory_bridge']['ros__parameters']

    controller_mode = (
        LaunchConfiguration('controller_mode').perform(context) or modes['default_mode']
    )
    if controller_mode not in modes['modes']:
        raise ValueError(
            f'Unknown controller_mode {controller_mode!r}; choose from {list(modes["modes"])}'
        )

    # MuJoCo reads its model from disk. Forward the same wrist/camera choices and
    # stiffness fit used by the URDF and droop controller.
    mujoco_model = ''
    mujoco_xml = ''
    plugin_params = []

    if hardware_type == 'mujoco':
        pkg_mujoco = FindPackageShare('so_arm_mujoco').perform(context)
        mujoco_args = {
            'so_arm_config': model,
            'scene': 'arena' if mujoco_arena else 'flat',
            '6dof': str(six_dof).lower(),
            'pgripper': str(pgripper).lower(),
            'wrist_camera_mjcf': wrist_camera,
        }
        if model == 'so101':
            mujoco_args.update(
                {
                    f'k_eff_{joint}': stiffness
                    for joint, stiffness in zip(DROOP_JOINTS, droop_profiles['real']['k_eff'])
                }
            )
        if six_dof:
            for name in (
                'wrist_yaw_lower',
                'wrist_yaw_upper',
                'wrist_roll_lower',
                'wrist_roll_upper',
                'wrist_flex_upper',
            ):
                if name in urdf_args:
                    mujoco_args[name] = urdf_args[name]

        command = [
            xacro,
            f'{pkg_mujoco}/mjcf/so_arm.mjcf.xacro',
            *[f'{key}:={value}' for key, value in mujoco_args.items()],
        ]
        mujoco_xml = subprocess.run(command, capture_output=True, text=True, check=True).stdout
        with tempfile.NamedTemporaryFile(
            mode='w',
            suffix='.xml',
            prefix=f'{model}_mujoco_',
            delete=False,
        ) as stream:
            stream.write(mujoco_xml)
            mujoco_model = stream.name

        # The external stop plugin has an absolute default service name. Override
        # it so one namespaced arm cannot operate another arm's emergency stop.
        plugin_params = [
            f'{pkg_mujoco}/config/mujoco_ros2_control_plugins.yaml',
            {'mujoco_plugins.emergency_stop_plugin.service_name': stop_service},
        ]
        if model == 'so101' and wrist_camera == 'true':
            plugin_params.append(
                f'{pkg_mujoco}/config/mujoco_ros2_control_plugins_so101_camera.yaml'
            )
            plugin_params.append(
                {
                    'mujoco_plugins.mujoco_camera_plugin.wrist_cam.frame_name': (
                        f'{frame_prefix}wrist_camera_' 'optical_frame'
                    ),
                }
            )

    # Build the URDF once and give exactly that description to both ROS nodes.
    # The normal arm keeps roll=5/gripper=6; 6DOF uses yaw=5/roll=6/gripper=7.
    if six_dof:
        for joint, default in [('wrist_roll', 6), ('gripper', 7)]:
            urdf_args[f'{joint}_motor_id'] = urdf_args.get(f'{joint}_6dof_motor_id', default)

    if serial_port:
        urdf_args['serial_port'] = serial_port
    if use_mock:
        urdf_args['use_mock'] = use_mock

    mock_enabled = str(urdf_args.get('use_mock', False)).lower() in ('true', '1')
    if (
        pgripper
        and hardware_type == 'real'
        and not mock_enabled
        and LaunchConfiguration('allow_unverified_hardware').perform(context) != 'true'
    ):
        raise ValueError(PGRIPPER_REAL_HARDWARE)
    urdf_args['ros2_control_hardware_type'] = hardware_type
    if hardware_type == 'mujoco':
        urdf_args.update(mujoco_model=mujoco_model, mujoco_headless=mujoco_headless)
    if model == 'so101':
        urdf_args.update(
            {'wrist_camera_urdf': wrist_camera, '6dof': six_dof, 'pgripper': pgripper}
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
    robot_description = {'robot_description': ParameterValue(urdf, value_type=str)}

    # Extend controller joint lists for the optional wrist. The three compensated
    # joints and their fitted coefficients retain their existing order.
    if six_dof:
        for node in controllers.values():
            params = node.get('ros__parameters', {})
            for field in ('joints', 'command_joints'):
                names = params.get(field, [])
                for roll in ('wrist_roll_joint', 'droop_compensator/wrist_roll_joint'):
                    yaw = roll.replace('wrist_roll_joint', 'wrist_yaw_joint')
                    if roll in names and yaw not in names:
                        names.insert(names.index(roll), yaw)
            constraints = params.get('constraints', {})
            if 'wrist_roll_joint' in constraints:
                constraints['wrist_yaw_joint'] = dict(constraints['wrist_roll_joint'])

    bridge_params['joint_names'] = joint_names_for_variant(bridge_params['joint_names'], six_dof)
    bridge_params['hardware_id'] = namespace or model  # same rule as follower.launch.py

    droop_profile = 'mujoco' if hardware_type == 'mujoco' else 'mock' if mock_enabled else 'real'
    droop_params = controllers['/**/droop_compensator']['ros__parameters']
    droop_params.update(droop_profiles[droop_profile])

    if hardware_type == 'mujoco':
        # MuJoCo position actuators accept one command mode at a time. Claiming
        # velocity too would switch the actuator away from position control.
        droop_params['interfaces'] = ['position']
        for name in ('so_arm_controller', 'arm_trajectory_controller'):
            controllers[f'/**/{name}']['ros__parameters']['command_interfaces'] = ['position']

        if model == 'so101':
            actuators = {
                a.get('name'): a for a in ElementTree.fromstring(mujoco_xml).iter('position')
            }
            droop_params['k_eff'] = [
                float(actuators[f'{joint}_joint'].get('kp')) for joint in DROOP_JOINTS
            ]

    # Every spawner reads the same resolved controller YAML, including on ROS
    # releases that do not forward controller_manager parameters to controllers.
    with tempfile.NamedTemporaryFile(
        mode='w',
        suffix='.yaml',
        prefix='so_arm_control_',
        delete=False,
    ) as stream:
        yaml.safe_dump(controllers, stream)
        control_yaml = stream.name

    # Hardware-specific telemetry is absent from the MuJoCo interface.
    joints = controllers['/**/joint_state_broadcaster']['ros__parameters']['joints']
    state_interfaces = ['effort']
    if hardware_type == 'real':
        state_interfaces += ['voltage', 'temperature', 'current', 'is_moving']

    telemetry = {
        '/**/state_interfaces_broadcaster': {
            'ros__parameters': {
                'interfaces': [
                    f'{joint}/{interface}' for joint in joints for interface in state_interfaces
                ],
            }
        }
    }
    with tempfile.NamedTemporaryFile(
        mode='w',
        suffix='.yaml',
        prefix='so_arm_state_ifaces_',
        delete=False,
    ) as stream:
        yaml.safe_dump(telemetry, stream)
        telemetry_yaml = stream.name

    # Only construct the selected hardware host. MuJoCo publishes its own clock.
    if hardware_type == 'mujoco':
        control_node = Node(
            package='mujoco_ros2_control',
            executable='ros2_control_node',
            parameters=[robot_description, control_yaml, *plugin_params, {'use_sim_time': True}],
            output='both',
        )
    else:
        control_node = Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[robot_description, control_yaml, {'use_sim_time': use_sim_time}],
            output='log',
            emulate_tty=True,
            arguments=['--ros-args', '--log-level', 'rclcpp:=ERROR'],
        )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time, 'frame_prefix': frame_prefix},
        ],
        output='log',
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', 'WARN'],
    )
    bridge = Node(
        package='so_arm_control',
        executable='joint_trajectory_bridge',
        name='joint_trajectory_bridge',
        parameters=[bridge_params],
        output='screen',
    )

    # Keep one host process per spawner stage. The standard spawner waits for the
    # controller manager; process-exit events sequence the stages without sleeps.
    spawner_options = {
        'package': 'controller_manager',
        'executable': 'spawner',
        'namespace': ros_namespace,
        'output': 'both',
    }
    manager_args = ['-c', controller_manager_name, '--controller-manager-timeout', '30']
    controller_args = [*manager_args, '--param-file', control_yaml]

    joint_state_spawner = Node(
        **spawner_options,
        arguments=['joint_state_broadcaster', *controller_args],
    )
    active_names = modes['modes'][controller_mode]
    active_spawner = Node(
        **spawner_options,
        # Activate droop_compensator with its consumers so ros2_control resolves
        # the chain in dependency order, rather than racing separate spawners.
        arguments=['droop_compensator', *active_names, *controller_args],
    )
    telemetry_spawner = Node(
        **spawner_options,
        arguments=['state_interfaces_broadcaster', *manager_args, '--param-file', telemetry_yaml],
    )

    motion_controllers = {name for names in modes['modes'].values() for name in names}
    inactive_names = sorted(motion_controllers - set(active_names))
    spawners = [joint_state_spawner, active_spawner, telemetry_spawner]
    if inactive_names:
        spawners.append(
            Node(
                **spawner_options,
                arguments=[*inactive_names, *controller_args, '--inactive'],
            )
        )

    startup_handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=current,
                on_exit=partial(_continue_startup, next_spawner=following),
            )
        )
        for current, following in zip(spawners, [*spawners[1:], None])
    ]

    return [
        GroupAction(
            [
                PushRosNamespace(namespace),
                SetParameter(name='use_sim_time', value=use_sim_time),
                *startup_handlers,
                robot_state_publisher,
                control_node,
                joint_state_spawner,
                bridge,
            ]
        )
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'pgripper',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'SO101 only: use the Norma Core ElRobot parallel gripper instead of the stock claw'
            ),
        ),
        DeclareLaunchArgument(
            'allow_unverified_hardware',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'Temporary gate: allow pgripper on real hardware although its pinion range is '
                'not calibrated against the servo yet. See so_arm_description README.'
            ),
        ),
        DeclareLaunchArgument(
            '6dof',
            default_value='false',
            choices=['true', 'false'],
            description='SO101 only: enable the additional wrist yaw joint',
        ),
        DeclareLaunchArgument(
            'model',
            default_value='so101',
            description='so100 or so101',
            choices=list(VALID_MODELS),
        ),
        DeclareLaunchArgument(
            'serial_port',
            default_value='',
            description='Serial port; empty uses xacro default (/dev/ttySERVO)',
        ),
        DeclareLaunchArgument(
            'use_mock',
            default_value='',
            description='true/false; empty uses xacro default (false)',
        ),
        DeclareLaunchArgument(
            'ros2_control_hardware_type',
            default_value='real',
            description='real or mujoco',
            choices=['real', 'mujoco'],
        ),
        DeclareLaunchArgument(
            'mujoco_headless',
            default_value='false',
            description='mujoco only: suppress viewer window.',
        ),
        DeclareLaunchArgument(
            'mujoco_arena',
            default_value='false',
            description=(
                'mujoco only: true adds a small tabletop workspace within reach - three '
                'graspable cubes and a tray - on top of the default flat skybox+floor scene.'
            ),
        ),
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='',
            description=(
                'Prefix for all published tf frame_ids (e.g. "leader/"); empty = no prefix, '
                'the single-arm default.'
            ),
        ),
        DeclareLaunchArgument(
            'wrist_camera_urdf',
            default_value='true',
            description=(
                'so101 only: false omits the wrist camera mount/links/joints from '
                'robot_description entirely (not just the driver node - see wrist_camera arg '
                'in so_arm_bringup for that).'
            ),
        ),
        DeclareLaunchArgument(
            'namespace', default_value='', description='ROS namespace for this arm'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=PythonExpression(
                [
                    "'",
                    LaunchConfiguration('ros2_control_hardware_type', default='real'),
                    "' == 'mujoco'",
                ]
            ),
            description=(
                'Use /clock; defaults to true for MuJoCo ' 'and false for real/mock hardware.'
            ),
        ),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='',
            description=(
                'Which motion controllers start active (config/controller_modes.yaml): teleop '
                '(so_arm_controller; empty = the file default_mode) or moveit.'
            ),
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
