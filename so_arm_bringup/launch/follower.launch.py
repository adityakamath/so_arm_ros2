#!/usr/bin/env python3
"""
Launch one arm with MoveIt, an optional wrist camera and the joystick buttons.

so_arm_control's control.launch.py plus so_arm_moveit's move_group.launch.py and the wrist camera.
The arm starts at the rest pose set in so_arm_description's urdf_config.yaml (the hardware's
initial position) and MoveIt plans and executes through the arm trajectory controller (controller
mode `moveit`).

Who commands the arm is explicit, one at a time (teleop_manager_node), with two switches:

  moveit true             MoveIt plans and executes, in RViz or from your own code (the default).
  moveit false            so_arm_controller writes joint positions to the arm. Two sources are
                          always subscribed: the leader arm's /leader/joint_states, and your own
                          node's sensor_msgs/JointState on `joint_commands_ext` (the joystick IK
                          of teleop.launch.py, visual servoing, a learned policy,
                          ...; any subset of the joints, capped at ext.max_velocity).
    use_leader true       the leader arm writes (the default).
    use_leader false      `joint_commands_ext` writes.

Each is a launch argument (`moveit:=false`, `use_leader:=false`) for the start-up value and a
SetBool service (`moveit`, `use_leader`) to change it while running; the latched `moveit_active`
and `use_leader_active` topics report the current state, and bool_toggle_node wraps each in a
Trigger (`moveit_toggle`, `use_leader_toggle`) for the joystick buttons. Starting teleop stops
MoveIt's controllers and starts so_arm_controller; stopping reverses it. It is refused while the
e-stop is active or while MoveIt is executing, and `use_leader` is refused while MoveIt is in
control. Teleop goes through a joint_state_switch_node (speed-limited ramp, freezes on the e-stop)
and joint_trajectory_bridge (joint limits, self-collision check). The leader arm itself is always
started separately (leader.launch.py, under /leader), on this computer or another one on the same
Zenoh network; if it is not running, the arm goes to the rest pose. RViz with the MotionPlanning
panel is the separate viz.launch.py; it works whoever is in control.

The follower always starts at the rest pose. While the leader is followed and stops publishing for
`timeout` seconds (config/leader_watchdog.yaml, default 1), leader_watchdog_node sends the
follower back to the rest pose (the gripper stays where it was); it follows the leader again once
that has published steadily for `resume_after` seconds (default 2). Set `moveit` to true to
use MoveIt again. Your own node's joint_commands_ext is guarded the same way: if it goes silent,
`ext_on_stale` (rest by default, or hold, none) decides what the arm does, and
the teleop diagnostic on `/diagnostics` reports it
(`diagnostic_aggregator:=true` also starts diagnostic_aggregator).
`follower_config:=<yaml>` overrides the defaults in config/follower.yaml and leader_watchdog.yaml.

target_visualizer_node always runs too: its marker sits at the joystick IK's target while
teleop.launch.py runs, and on the end effector otherwise. joy_teleop always runs, in every mode
(config/joy_teleop.yaml): the sticks publish `target_teleop`
and `gripper_teleop` for the joystick IK (teleop.launch.py), and the buttons
call the toggles. The joy node itself starts with `joy:=true`; otherwise run
`ros2 run joy joy_node` on the machine with the controller plugged in. `joy_teleop_config:=<yaml>`
overrides the mapping for another controller.

Needs MoveIt installed (see so_arm_moveit's README); so_arm_bringup doesn't depend on it.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import load_config, VALID_MODELS
from so_arm_control.utilities.ros import public_service_event
import yaml


def launch_setup(context):
    def cfg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    def share(package: str, *path: str) -> str:
        return '/'.join([get_package_share_directory(package), *path])

    def include(path: str, **arguments) -> IncludeLaunchDescription:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
        )

    six_dof = cfg('6dof')
    pgripper = cfg('pgripper')
    # MoveIt's controllers and so_arm_controller (teleop) can't command the same joints. The
    # stack starts in MoveIt's mode; teleop_manager_node swaps them when teleop starts.
    mode = 'moveit'
    namespace = cfg('namespace')
    frame_prefix = cfg('frame_prefix')
    wrist_camera_urdf = cfg('wrist_camera_urdf')
    use_sim_time = cfg('use_sim_time')
    start_with_moveit = cfg('moveit') == 'true'
    use_leader = cfg('use_leader') == 'true'

    def control() -> IncludeLaunchDescription:
        """Start the control stack at urdf_config's rest pose."""
        return include(
            share('so_arm_control', 'launch', 'control.launch.py'),
            model=cfg('model'),
            **{'6dof': six_dof},
            pgripper=pgripper,
            allow_unverified_hardware=cfg('allow_unverified_hardware'),
            serial_port=cfg('serial_port'),
            use_mock=cfg('use_mock'),
            use_sim_time=use_sim_time,
            ros2_control_hardware_type=cfg('ros2_control_hardware_type'),
            mujoco_headless=cfg('mujoco_headless'),
            mujoco_arena=cfg('mujoco_arena'),
            frame_prefix=frame_prefix,
            namespace=namespace,
            wrist_camera_urdf=wrist_camera_urdf,
            controller_mode=mode,
        )

    # Controller spawners sequence themselves; MoveIt waits for the action servers.
    moveit = include(
        share('so_arm_moveit', 'launch', 'move_group.launch.py'),
        model=cfg('model'),
        **{'6dof': six_dof},
        pgripper=pgripper,
        namespace=namespace,
        frame_prefix=frame_prefix,
        use_sim_time=use_sim_time,
        wrist_camera_urdf=wrist_camera_urdf,
        kinematics_solver=cfg('kinematics_solver'),
    )

    # Teleop path: the teleop input (/leader/joint_states, or joint_commands_ext from your
    # own node) -> joint_state_switch_node -> joint_commands -> joint_trajectory_bridge ->
    # so_arm_controller. The switch limits the speed of each step and freezes while
    # emergency_stop_active is true; the bridge clamps to the joint limits and resolves
    # self-collisions. teleop_manager_node's `moveit` service decides who is in control: MoveIt
    # or teleop. leader_watchdog_node sends the arm back to the rest pose (the switch's
    # higher-priority `rest` input) while the chosen source is silent. The switch and
    # bool_toggle_node take their parameters from config/follower.yaml only. bool_toggle_node is
    # the e-stop:
    # it wraps the hardware's /emergency_stop service in an emergency_stop_toggle Trigger and
    # publishes emergency_stop_active, which the switch and the bridge both obey.
    with open(share('so_arm_control', 'config', 'controller_modes.yaml')) as stream:
        controller_modes = yaml.safe_load(stream)['modes']
    bridge_params = load_config(
        share('so_arm_control', 'config', 'joint_trajectory_bridge.yaml'), six_dof == 'true'
    )['/**/joint_trajectory_bridge']['ros__parameters']
    bridge_joints = bridge_params['joint_names']
    user_config = [cfg('follower_config')] if cfg('follower_config') else []

    def teleop_nodes() -> list:
        use_sim = use_sim_time.lower() in ('true', '1')
        # The switch node is on while teleop runs (`moveit_active` false). Its inputs: your
        # node's `ext` (joint_commands_ext), the `leader` (chosen with the `use_leader` service)
        # and `rest`, which outranks both while the watchdog says the chosen source is lost.
        switch_inputs = {
            'enabled_topic': 'moveit_active',
            'enabled_invert': True,
            'initial_use_leader': use_leader,
        }
        nodes = [
            Node(
                package='so_arm_control',
                executable='joint_state_switch_node',
                name='joint_state_switch_node',
                namespace=namespace,
                output='screen',
                remappings=[public_service_event('use_leader')],
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'joint_states_topic': 'joint_states',
                        'use_sim_time': use_sim,
                        **switch_inputs,
                    },
                    *user_config,
                ],
            ),
            Node(
                package='so_arm_bringup',
                executable='teleop_manager_node',
                name='teleop_manager_node',
                namespace=namespace,
                output='screen',
                remappings=[public_service_event('moveit')],
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'moveit_controllers': controller_modes['moveit'],
                        'teleop_controllers': controller_modes['teleop'],
                        'initial_moveit': start_with_moveit,
                        'use_sim_time': use_sim,
                    },
                    *user_config,
                ],
            ),
            Node(
                package='so_arm_control',
                executable='bool_toggle_node',
                name='bool_toggle_node',
                namespace=namespace,
                output='screen',
                # It reads the e-stop's events, which the control stack publishes under this name.
                remappings=[public_service_event('emergency_stop')],
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'toggles': ['emergency_stop', 'moveit', 'use_leader'],
                        'use_sim_time': use_sim,
                    },
                ],
            ),
        ]
        nodes.append(
            Node(
                package='so_arm_bringup',
                executable='leader_watchdog_node',
                name='leader_watchdog_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'leader_watchdog.yaml'),
                    {
                        'use_sim_time': use_sim,
                        'hardware_id': namespace.strip('/') or cfg('model'),
                        'model': cfg('model'),
                        'joint_names': bridge_joints,
                    },
                    *user_config,
                ],
            )
        )
        # The frames of the twist and the marker follow the namespace or frame_prefix, like
        # teleop_ik_node's.
        prefix = frame_prefix.strip() or (
            f"{namespace.strip('/')}/" if namespace.strip('/') else ''
        )
        # Always shown too: the target marker sits at teleop_ik_node's `ik_target` frame while
        # teleop.launch.py runs, and sticks to the end effector otherwise.
        nodes.append(
            Node(
                package='so_arm_bringup',
                executable='target_visualizer_node',
                name='target_visualizer_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'target_visualizer.yaml'),
                    {
                        'use_sim_time': use_sim,
                        'parent_frame': f'{prefix}base_footprint',
                        'target_frame': f'{prefix}ik_target',
                        'end_effector_frame': f'{prefix}end_effector_link',
                    },
                ],
            )
        )
        # joy_teleop always runs, in every mode: the sticks for the joystick IK, the buttons for
        # the toggles.
        joy_teleop_config = [share('so_arm_bringup', 'config', 'joy_teleop.yaml')]
        if cfg('joy_teleop_config'):
            joy_teleop_config.append(cfg('joy_teleop_config'))
        nodes.append(
            Node(
                package='joy_teleop',
                executable='joy_teleop',
                name='joy_teleop',
                namespace=namespace,
                output='screen',
                parameters=[
                    *joy_teleop_config,
                    {'use_sim_time': use_sim},
                    {'teleop.axis_mappings.header-frame_id.value': f'{prefix}base_footprint'}
                    if prefix
                    else {},
                ],
            )
        )
        if cfg('joy') == 'true':
            # The driver for the controller plugged in here: its settings (deadzone, autorepeat)
            # sit next to the button mapping. Off by default, as the controller may be plugged
            # into another computer.
            nodes.append(
                Node(
                    package='joy',
                    executable='joy_node',
                    name='joy_node',
                    namespace=namespace,
                    output='screen',
                    parameters=[*joy_teleop_config, {'use_sim_time': use_sim}],
                )
            )
        if cfg('diagnostic_aggregator') == 'true':
            nodes.append(
                Node(
                    package='diagnostic_aggregator',
                    executable='aggregator_node',
                    output='screen',
                    parameters=[
                        share('so_arm_bringup', 'config', 'diagnostic_aggregator.yaml'),
                        {'use_sim_time': use_sim},
                    ],
                )
            )
        return nodes

    return [control(), moveit, *teleop_nodes()]


def generate_launch_description():
    # Match control.launch.py when use_mock is left empty: use the xacro YAML default.
    description_share = get_package_share_directory('so_arm_description')
    with open(f'{description_share}/config/urdf_config.yaml') as stream:
        mock_default = str(yaml.safe_load(stream).get('use_mock', False)).lower()

    # Gated here, not in control.launch.py (a camera isn't control): no camera under mock or
    # mujoco, and none without the URDF mount.
    wrist_camera_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('so_arm_bringup'), 'launch', 'wrist_camera.launch.py']
            )
        ),
        launch_arguments={'namespace': LaunchConfiguration('namespace')}.items(),
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration('wrist_camera'),
                    "' == 'true' and '",
                    LaunchConfiguration('ros2_control_hardware_type'),
                    "' == 'real' and ('",
                    LaunchConfiguration('use_mock'),
                    "' or '",
                    mock_default,
                    "').lower() not in ('true', '1') and '",
                    LaunchConfiguration('wrist_camera_urdf'),
                    "' == 'true'",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'moveit',
                default_value='true',
                choices=['true', 'false'],
                description=(
                    'true (default): MoveIt plans and executes. false: so_arm_controller writes '
                    'joint positions to the arm (from the leader arm, or your own node on '
                    'joint_commands_ext) instead. Change it while running with the `moveit` '
                    'SetBool service or the moveit_toggle Trigger.'
                ),
            ),
            DeclareLaunchArgument(
                'use_leader',
                default_value='true',
                choices=['true', 'false'],
                description=(
                    'Teleop source at start-up: true = the leader arm (leader.launch.py, started '
                    'separately; the arm goes to the rest pose while it is not running), '
                    'false = your own node on joint_commands_ext. '
                    'Change it in teleop mode with the `use_leader` SetBool service.'
                ),
            ),
            DeclareLaunchArgument(
                'joy',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'true: also start joy_node (the controller driver, config/joy_teleop.yaml) on '
                    'this computer. false (default): run `ros2 run joy joy_node` yourself, '
                    'where the controller is plugged in.'
                ),
            ),
            DeclareLaunchArgument(
                'joy_teleop_config',
                default_value='',
                description=(
                    'Path of a parameters YAML for joy_teleop and joy_node, loaded after '
                    'config/joy_teleop.yaml (the Steam Deck mapping), so it only needs the keys '
                    'it changes: another controller, other buttons.'
                ),
            ),
            DeclareLaunchArgument(
                'follower_config',
                default_value='',
                description=(
                    'Path of a parameters YAML for the teleop stack (the external input, the '
                    'teleop manager, the leader watchdog); loaded after '
                    'config/follower.yaml and config/leader_watchdog.yaml, so it only needs '
                    'the keys it changes.'
                ),
            ),
            DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(
                'pgripper',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'SO101 only: use the Norma Core ElRobot parallel gripper instead of the '
                    'stock claw.'
                ),
            ),
            DeclareLaunchArgument(
                'allow_unverified_hardware',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'Temporary gate: allow pgripper on real hardware although its pinion range '
                    'is not calibrated against the servo yet. See so_arm_description README.'
                ),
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
                description='mujoco only: true adds the tabletop workspace (cubes and a tray).',
            ),
            DeclareLaunchArgument(
                'namespace', default_value='', description='ROS namespace for this arm'
            ),
            DeclareLaunchArgument(
                'frame_prefix',
                default_value='',
                description=(
                    'Prefix for all published tf frame_ids (e.g. "leader/"); empty = '
                    '"<namespace>/" or none.'
                ),
            ),
            DeclareLaunchArgument(
                'wrist_camera_urdf',
                default_value='true',
                description=(
                    'so101 only: false omits the wrist camera mount/links/joints from '
                    'robot_description (for both control and the MoveIt planning model), and '
                    'also disables wrist_camera_node.'
                ),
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
                description='Use /clock; defaults to true for MuJoCo and false for real/mock.',
            ),
            DeclareLaunchArgument(
                'diagnostic_aggregator',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'Also start diagnostic_aggregator for the teleop diagnostics on '
                    '/diagnostics (needs the ROS package diagnostic_aggregator).'
                ),
            ),
            DeclareLaunchArgument(
                'wrist_camera',
                default_value='true',
                description=(
                    'Launch wrist_camera_node (real hardware only). Forced off when '
                    'wrist_camera_urdf is false.'
                ),
            ),
            DeclareLaunchArgument(
                'kinematics_solver',
                default_value='pick_ik',
                choices=['pick_ik', 'kdl'],
                description='IK solver for pose goals; kdl is the fallback to pick_ik.',
            ),
            OpaqueFunction(function=launch_setup),
            wrist_camera_node,
        ]
    )
