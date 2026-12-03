#!/usr/bin/env python3
"""SO-ARM control stack: robot_state_publisher, controller_manager, JSB, so_arm_controller
(arm + gripper), joint_trajectory_bridge. Control only - see so_arm_bringup for a launch
file that composes this with teleop.launch.py.
"""

import os
import subprocess
import tempfile
import xml.etree.ElementTree as ElementTree

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from so_arm_control.so_arm_utils.namespacing import (
    in_namespace, namespace_arg, resolve_frame_prefix,
)
from so_arm_control.so_arm_utils.robot_description import urdf_xacro_cmd
from so_arm_control.so_arm_utils.robot_paths import VALID_MODELS


# The joints sag_compensator compensates, in the order of sag_compensator.yaml's lists.
SAG_JOINTS = ('shoulder_lift', 'elbow_flex', 'wrist_flex')


def launch_setup(context):
    model = LaunchConfiguration('model').perform(context)
    serial_port = LaunchConfiguration('serial_port').perform(context)
    use_mock = LaunchConfiguration('use_mock').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    effective_hw_type = LaunchConfiguration('ros2_control_hardware_type').perform(context)
    mujoco_headless = LaunchConfiguration('mujoco_headless').perform(context)
    mujoco_arena = LaunchConfiguration('mujoco_arena').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context)
    frame_prefix = resolve_frame_prefix(
        namespace, LaunchConfiguration('frame_prefix').perform(context))
    wrist_camera_urdf = LaunchConfiguration('wrist_camera_urdf').perform(context)

    pkg_desc = FindPackageShare('so_arm_description').perform(context)
    pkg_ctrl = FindPackageShare('so_arm_control').perform(context)
    # Resolved unconditionally, not just under the mujoco branch below - mujoco_control_node's
    # plugin config (further down) needs it regardless of effective_hw_type, since that Node is
    # always constructed, just conditionally launched.
    pkg_mujoco = FindPackageShare('so_arm_mujoco').perform(context)
    xacro = FindExecutable(name='xacro').perform(context)

    # MJCF must land on disk (mesh paths are filesystem-based), unlike robot_description below.
    if effective_hw_type == 'mujoco':
        # mujoco_arena is a plain on/off switch at the launch-argument level; the richer
        # flat/arena/none scene selector (mjcf/scenes/) lives one layer down, in
        # so_arm.mjcf.xacro's own "scene" arg - 'none' isn't exposed here since composing this
        # arm into an external scene isn't a launch-time concern.
        scene = 'arena' if mujoco_arena.lower() == 'true' else 'flat'
        # The simulated SO-101 sags like the real one: its load-carrying joints get the stiffness
        # fitted in sag_compensator.yaml (so_arm_mujoco's xacro applies its own floor and scaling).
        sag_fit = yaml.safe_load(open(f'{pkg_ctrl}/config/sag_compensator.yaml'))[model]['real']
        k_eff_args = ([f'k_eff_{joint}:={k_eff}' for joint, k_eff in zip(
            SAG_JOINTS, sag_fit['k_eff'])] if model == 'so101' else [])
        mjcf_xml = subprocess.run(
            [xacro, f'{pkg_mujoco}/mjcf/so_arm.mjcf.xacro', f'so_arm_config:={model}',
             f'scene:={scene}', *k_eff_args],
            capture_output=True, text=True, check=True,
        ).stdout
        mjcf_file = tempfile.NamedTemporaryFile(
            mode='w', suffix='.xml', prefix=f'{model}_mujoco_', delete=False)
        mjcf_file.write(mjcf_xml)
        mjcf_file.close()
        final_mujoco_model = mjcf_file.name
    else:
        final_mujoco_model = ''

    xacro_cmd = urdf_xacro_cmd(
        xacro, pkg_desc, pkg_ctrl, model, serial_port=serial_port, use_mock=use_mock,
        hardware_type=effective_hw_type, mujoco_model=final_mujoco_model,
        mujoco_headless=mujoco_headless, wrist_camera_urdf=wrist_camera_urdf,
    )

    robot_description = {
        'robot_description': ParameterValue(Command([xacro_cmd]), value_type=str)
    }

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='log',
        parameters=[robot_description, {'use_sim_time': use_sim_time, 'frame_prefix': frame_prefix}],
        name='robot_state_publisher',
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', 'WARN'],
    )

    control_yaml = f'{pkg_ctrl}/config/control.yaml'

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, control_yaml, {'use_sim_time': use_sim_time}],
        output='log',
        emulate_tty=True,
        arguments=['--ros-args', '--log-level', 'rclcpp:=ERROR'],
    )

    # emergency_stop_plugin (mujoco_ros2_plugins) always applies; mujoco_camera_plugin
    # (mujoco_ros2_control_plugins) only when the model actually has the wrist_cam camera in
    # its MJCF - so100 has none, and SO101 drops it entirely when wrist_camera_urdf:=false.
    mujoco_plugin_params = [f'{pkg_mujoco}/config/mujoco_ros2_control_plugins.yaml']
    if model == 'so101' and wrist_camera_urdf.lower() == 'true':
        mujoco_plugin_params.append(
            f'{pkg_mujoco}/config/mujoco_ros2_control_plugins_so101_camera.yaml')

    # Hosts the MuJoCo sim itself; always needs use_sim_time regardless of the launch arg.
    mujoco_control_node = Node(
        package='mujoco_ros2_control',
        executable='ros2_control_node',
        parameters=[
            robot_description, control_yaml, *mujoco_plugin_params, {'use_sim_time': True},
        ],
        output='both',
    )

    control_node = mujoco_control_node if effective_hw_type == 'mujoco' else controller_manager

    bridge_config = f'{pkg_ctrl}/config/joint_trajectory_bridge.yaml'

    joint_trajectory_bridge_node = Node(
        package='so_arm_control',
        executable='joint_trajectory_bridge',
        name='joint_trajectory_bridge',
        output='screen',
        parameters=[bridge_config],
    )

    # Lyrical+ no longer forwards the controller_manager's parameters to controllers, so the
    # spawners load control.yaml themselves.
    spawner_params = (['--param-file', control_yaml]
                      if os.environ.get('ROS_DISTRO') in ('lyrical', 'rolling') else [])
    joint_state_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '-c', 'controller_manager',
                   '--controller-manager-timeout', '30', *spawner_params], output='both',
    )
    # /dynamic_joint_states is gone on Lyrical, so extra state goes through state_interfaces_broadcaster.
    # Voltage/temperature/current/is_moving exist on real hardware only (see the URDF's ros2_control block).
    joints = yaml.safe_load(open(control_yaml))['/**/joint_state_broadcaster']['ros__parameters']['joints']
    state_ifaces = ['effort']
    if effective_hw_type == 'real':
        state_ifaces += ['voltage', 'temperature', 'current', 'is_moving']
    with tempfile.NamedTemporaryFile(
            mode='w', suffix='.yaml', prefix='so_arm_state_ifaces_', delete=False) as f:
        yaml.safe_dump({'/**/state_interfaces_broadcaster': {'ros__parameters': {
            'interfaces': [f'{j}/{i}' for j in joints for i in state_ifaces]}}}, f)
    state_interfaces_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['state_interfaces_broadcaster', '-c', 'controller_manager',
                   '--controller-manager-timeout', '30', '--param-file', f.name], output='both',
    )
    # Motion controllers that would fight over the same joints are all loaded, but only the
    # selected mode's are activated (controller_modes.yaml); the rest start --inactive.
    modes = yaml.safe_load(open(f'{pkg_ctrl}/config/controller_modes.yaml'))
    controller_mode = LaunchConfiguration('controller_mode').perform(context) or modes['default_mode']
    active_motion = set(modes['modes'][controller_mode])
    motion_controllers = sorted({c for names in modes['modes'].values() for c in names})

    # sag_compensator is chained in front of the hardware: the motion controllers write to
    # it, not to the joints. It is active in every mode and is spawned in the same call as the mode's
    # active motion controllers, which ros2_control then activates together in dependency order (a
    # separate, earlier spawner raced the activation of the controllers chained to it).
    # control.yaml's parameters plus the block for this model and hardware type (sag_compensator.yaml,
    # the file to edit for your own arm) go to that call as one file.
    sag_profile = ('mujoco' if effective_hw_type == 'mujoco'
                   else 'mock' if use_mock.lower() == 'true' else 'real')
    effective_control = yaml.safe_load(open(control_yaml))
    sag_params = effective_control['/**/sag_compensator']['ros__parameters']
    sag_params.update(yaml.safe_load(open(f'{pkg_ctrl}/config/sag_compensator.yaml'))[model][sag_profile])
    if sag_profile == 'mujoco' and model == 'so101':
        # It has to cancel the stiffness the simulated servos actually got, so read it from the model.
        actuators = {a.get('name'): a for a in ElementTree.fromstring(mjcf_xml).iter('position')}
        sag_params['k_eff'] = [float(actuators[f'{joint}_joint'].get('kp')) for joint in SAG_JOINTS]
    with tempfile.NamedTemporaryFile(
            mode='w', suffix='.yaml', prefix='so_arm_control_', delete=False) as f:
        yaml.safe_dump(effective_control, f)
    active_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['sag_compensator', *[n for n in motion_controllers if n in active_motion],
                   '-c', 'controller_manager', '--controller-manager-timeout', '30',
                   '--param-file', f.name], output='both',
    )

    # One process for all the inactive controllers: fewer Python processes starting at once, and
    # overlapping spawners hung the Jazzy test run at shutdown.
    inactive_names = [n for n in motion_controllers if n not in active_motion]
    inactive_spawners = [Node(
        package='controller_manager', executable='spawner',
        arguments=[*inactive_names, '-c', 'controller_manager', '--controller-manager-timeout',
                   '30', *spawner_params, '--inactive'],
        output='both',
    )] if inactive_names else []

    # NOTE: lekiwi_control's stagger pattern (RegisterEventHandler+OnProcessStart) is NOT used
    # here - actions fired from an event handler callback run outside the synchronous visit
    # tree that PushRosNamespace relies on to apply namespacing, so under leader_follower's
    # namespaced groups those spawners would silently target the wrong (unnamespaced)
    # controller_manager. Plain TimerActions stay inside that tree and are namespace-safe.
    controller_spawner_actions = [
        TimerAction(period=2.0, actions=[joint_state_broadcaster_spawner]),
        TimerAction(period=2.5, actions=[active_spawner]),
        # After the active controllers: overlapping spawners hung the Jazzy test run at shutdown.
        TimerAction(period=3.0, actions=[state_interfaces_broadcaster_spawner]),
        *[TimerAction(period=3.5 + 0.5 * i, actions=[spawner])
          for i, spawner in enumerate(inactive_spawners)],
    ]

    return in_namespace(namespace, [
        robot_state_publisher_node,
        control_node,
        *controller_spawner_actions,
        joint_trajectory_bridge_node,
    ])


def generate_launch_description():
    declared_arguments = [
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
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator.',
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
        namespace_arg(),
        DeclareLaunchArgument(
            'controller_mode',
            default_value='',
            description=(
                'Which motion controllers start active (config/controller_modes.yaml): teleop '
                '(so_arm_controller; empty = the file default_mode), moveit, or servo.'
            ),
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
