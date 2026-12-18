#!/usr/bin/env python3
"""
Launch one arm with MoveIt, an optional wrist camera, the joystick buttons and the source switches.

so_arm_control's control.launch.py plus so_arm_moveit's move_group.launch.py and the wrist camera.
The arm starts at the rest pose set in so_arm_description's urdf_config.yaml (the hardware's
initial position) and MoveIt plans and executes through the arm trajectory controller (controller
mode `moveit`).

Who commands the arm is a tree of switches. Each is a SetBool service, a launch argument for the
start-up value, and a latched `<name>_active` topic; bool_toggle_node wraps each in a Trigger
`<name>_toggle`, which the joystick (joy_teleop, always running) calls:

  teleop false            MoveIt plans and executes, in RViz or from your own code (the default).
  teleop true             so_arm_controller writes joint positions to the arm. Which source
                          writes is chosen by joint_state_switch_node, from three more switches:
    autonomous true       your autonomous node's JointState on `joint_commands_ext`.
    autonomous false      a person drives:
      debug true            the GUI sliders on `joint_commands_debug`.
      use_leader true       the leader arm's /leader/joint_states (the default).
      use_leader false      the joystick IK on `joint_commands_joystick`.

Any number of sources can publish at once; only the chosen one is forwarded, and if it has not
published the arm holds. `autonomous`, `use_leader` and `debug` are remembered whatever the arm is
doing, so they can be set before teleop starts. Starting teleop stops MoveIt's controllers and
starts so_arm_controller; stopping reverses that. It is refused while the e-stop is active or
while MoveIt is executing. Teleop goes through a joint_state_switch_node (speed-limited ramp,
freezes on the e-stop) and joint_trajectory_bridge (joint limits, self-collision check). The leader
arm itself is always started separately (leader.launch.py, under /leader), on this computer or
another one on the same Zenoh network; so are the joystick IK (so_arm_control's teleop.launch.py),
your autonomous node and the GUI sliders. RViz with the MotionPlanning panel is the separate
viz.launch.py; it works whoever is in control.

source_watchdog_node guards the chosen source: after `timeout` seconds of silence
(config/source_watchdog.yaml, default 1) the follower holds or goes to the rest pose, as that
source's `<source>_on_stale` says, and it follows the source again once it has published steadily
for `resume_after` seconds (default 2). The teleop diagnostic on `/diagnostics` reports it
(`diagnostic_aggregator:=true` also starts diagnostic_aggregator).
`follower_config:=<yaml>` overrides the defaults in config/follower.yaml and source_watchdog.yaml.

joy_teleop always runs, in every mode (config/joystick.yaml): the sticks publish `target_teleop`
and `gripper_teleop` for the joystick IK, and the buttons call the toggles. The joy node itself is
not started: run `ros2 run joy joy_node` on the machine with the controller plugged in.

Needs MoveIt installed (see so_arm_moveit's README); so_arm_bringup doesn't depend on it, and
teleop.launch.py, which starts this launch, needs it too.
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
    teleop = cfg('teleop') == 'true'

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

    # Teleop path: the chosen source (/leader/joint_states, joint_commands_joystick,
    # joint_commands_ext or joint_commands_debug) -> joint_state_switch_node -> joint_commands ->
    # joint_trajectory_bridge -> so_arm_controller. The switch limits the speed of each step and
    # freezes while emergency_stop_active is true; the bridge clamps to the joint limits and
    # resolves self-collisions. teleop_manager_node's `teleop` service decides who is in control:
    # MoveIt or teleop. source_watchdog_node sends the arm back to the rest pose, or holds it (the
    # switch's higher-priority `rest` input), while the chosen source is lost. The switch and
    # bool_toggle_node take their parameters from config/follower.yaml. bool_toggle_node wraps each
    # SetBool switch in a Trigger toggle for the joystick, and the hardware's /emergency_stop
    # service in emergency_stop_toggle, publishing emergency_stop_active, which the switch and the
    # bridge both obey.
    with open(share('so_arm_control', 'config', 'controller_modes.yaml')) as stream:
        controller_modes = yaml.safe_load(stream)['modes']
    bridge_params = load_config(
        share('so_arm_control', 'config', 'joint_trajectory_bridge.yaml'), six_dof == 'true'
    )['/**/joint_trajectory_bridge']['ros__parameters']
    bridge_joints = bridge_params['joint_names']
    user_config = [cfg('follower_config')] if cfg('follower_config') else []

    def teleop_nodes() -> list:
        use_sim = use_sim_time.lower() in ('true', '1')
        # The switch node is on while teleop is. Its four sources and `rest`, which outranks them
        # while the watchdog says the chosen source is lost. The three switches start as the
        # launch arguments say.
        switch_inputs = {
            'enabled_topic': 'teleop_active',
            'rest.topic': 'leader_rest_pose',
            'rest.status_topic': 'fallback_active',
            'initial_autonomous': cfg('autonomous') == 'true',
            'initial_use_leader': cfg('use_leader') == 'true',
            'initial_debug': cfg('debug') == 'true',
        }
        nodes = [
            Node(
                package='so_arm_control',
                executable='joint_state_switch_node',
                name='joint_state_switch_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'inputs': ['rest', 'leader', 'joystick', 'ext', 'debug'],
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
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'moveit_controllers': controller_modes['moveit'],
                        'teleop_controllers': controller_modes['teleop'],
                        'initial_teleop': teleop,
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
                parameters=[
                    share('so_arm_bringup', 'config', 'follower.yaml'),
                    {
                        'toggles': [
                            'emergency_stop', 'teleop', 'autonomous', 'use_leader', 'debug'
                        ],
                        'use_sim_time': use_sim,
                    },
                ],
            ),
        ]
        nodes.append(
            Node(
                package='so_arm_bringup',
                executable='source_watchdog_node',
                name='source_watchdog_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'source_watchdog.yaml'),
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
        # Always running, in every mode: the sticks for the joystick IK, the buttons for the
        # toggles. The twist's frame follows the namespace or frame_prefix like teleop_ik_node's.
        prefix = frame_prefix.strip() or (
            f"{namespace.strip('/')}/" if namespace.strip('/') else ''
        )
        nodes.append(
            Node(
                package='joy_teleop',
                executable='joy_teleop',
                name='joy_teleop',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'joystick.yaml'),
                    {'use_sim_time': use_sim},
                    {'teleop.axis_mappings.header-frame_id.value': f'{prefix}base_footprint'}
                    if prefix
                    else {},
                ],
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
                'teleop',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'true: so_arm_controller writes joint positions to the arm (from the '
                    'source that the autonomous, debug and use_leader switches choose) instead '
                    'of MoveIt. Change it while running with the `teleop` SetBool service or '
                    'the teleop_toggle Trigger; false (default) = MoveIt plans and executes.'
                ),
            ),
            DeclareLaunchArgument(
                'autonomous',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'Start-up value of the `autonomous` switch (teleop only): true = your '
                    'autonomous node on joint_commands_ext writes to the arm; false = a person '
                    'drives (the leader, the joystick or the debug sliders). Change it while '
                    'running with the `autonomous` SetBool service or the autonomous_toggle '
                    'Trigger.'
                ),
            ),
            DeclareLaunchArgument(
                'use_leader',
                default_value='true',
                choices=['true', 'false'],
                description=(
                    'Start-up value of the `use_leader` switch (teleop, autonomous false, debug '
                    'false): true = the leader arm; false = the joystick IK. Change it while '
                    'running with the `use_leader` SetBool service or the use_leader_toggle '
                    'Trigger.'
                ),
            ),
            DeclareLaunchArgument(
                'debug',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'Start-up value of the `debug` switch (teleop, autonomous false): true = '
                    'only joint_commands_debug (the GUI sliders) writes to the arm. Change it '
                    'while running with the `debug` SetBool service or the debug_toggle '
                    'Trigger.'
                ),
            ),
            DeclareLaunchArgument(
                'follower_config',
                default_value='',
                description=(
                    'Path of a parameters YAML for the follower stack (the source switches, the '
                    'teleop manager, the source watchdog); loaded after '
                    'config/follower.yaml and config/source_watchdog.yaml, so it only needs '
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
                    'stock claw. Not supported with a leader arm yet.'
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
