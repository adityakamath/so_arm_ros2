#!/usr/bin/env python3
"""
Launch one arm with MoveIt, an optional wrist camera and an optional leader arm.

so_arm_control's control.launch.py plus so_arm_moveit's move_group.launch.py and the wrist camera.
Joystick/GUI teleop with record/replay is the separate teleop.launch.py. Without a leader the arm
starts at the rest pose set in so_arm_description's urdf_config.yaml (the hardware's initial
position) and MoveIt plans and executes through the arm trajectory controller (controller mode
`moveit`).

Who commands the arm is explicit, one at a time (tracking_manager_node):

  tracking false          MoveIt plans and executes, in RViz or from your own code (the default).
  tracking true           the arm tracks joint positions. Two sources are always
                          subscribed: your own node's sensor_msgs/JointState on
                          `joint_commands_ext` (visual servoing, a learned policy, ...; any
                          subset of the joints, capped at ext.max_velocity), and with a leader the
                          leader arm's /leader/joint_states. `use_leader` picks the leader (true,
                          the default) or your node (false).

Both are launch arguments (`tracking:=true`, `use_leader:=false`) for the start-up choice and
SetBool services (`tracking`, `use_leader`) to change it while running; the latched
`tracking_active` and `use_leader_active` topics report the current state. Starting to track stops
MoveIt's controllers and starts so_arm_controller; stopping reverses that. It is refused while the
e-stop is active or while MoveIt is executing, and `use_leader` is refused while MoveIt is in
control. Tracking goes through a joint_state_switch_node (speed-limited ramp, freezes on the
e-stop) and joint_trajectory_bridge (joint limits, self-collision check). `leader:=local` also
starts a read-only leader arm (leader.launch.py, under /leader) on this machine; `leader:=remote`
expects it to be started separately, on this computer or another one on the same Zenoh network.
RViz with the MotionPlanning panel is the separate viz.launch.py; it works whoever is in control.

The follower always starts at the rest pose. While the leader is tracked and stops publishing for
`timeout` seconds (config/leader_watchdog.yaml, default 1), leader_watchdog_node sends the
follower back to the rest pose (the gripper stays where it was); it follows the leader again once
that has published steadily for `resume_after` seconds (default 2). Set `tracking` to false to
use MoveIt again. Your own node's joint_commands_ext is guarded the same way: if it goes silent,
`ext_on_stale` (hold by default, or rest, none) decides what the arm does, and
the tracking diagnostic on `/diagnostics` reports it
(`diagnostic_aggregator:=true` also starts diagnostic_aggregator).
`skills:=true` also starts the skill server (config/skills.yaml): pick, place, move_to_pose and
gripper actions for a vision client.
`tracking_config:=<yaml>` overrides the defaults in config/tracking.yaml and leader_watchdog.yaml.

Needs MoveIt installed (see so_arm_moveit's README); so_arm_bringup doesn't depend on it, so
teleop.launch.py keeps working without it.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import joint_names_for_variant, VALID_MODELS
import yaml

LEADERS = ('', 'false', 'local', 'remote')  # '' and 'false' both mean no leader


def launch_setup(context):
    def cfg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    def share(package: str, *path: str) -> str:
        return '/'.join([get_package_share_directory(package), *path])

    def include(path: str, **arguments) -> IncludeLaunchDescription:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
        )

    leader = cfg('leader') or 'false'
    six_dof = cfg('6dof')
    if leader != 'false' and six_dof == 'true':
        raise ValueError('6dof is not supported with a leader arm yet')
    pgripper = cfg('pgripper')
    if leader != 'false' and pgripper == 'true':
        raise ValueError('pgripper is not supported with a leader arm yet')
    # MoveIt's controllers and so_arm_controller (tracking) can't command the same joints. The
    # stack starts in MoveIt's mode; tracking_manager_node swaps them when tracking starts.
    mode = 'moveit'
    namespace = cfg('namespace')
    frame_prefix = cfg('frame_prefix')
    wrist_camera_urdf = cfg('wrist_camera_urdf')
    use_sim_time = cfg('use_sim_time')
    tracking = cfg('tracking') == 'true'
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

    # Tracking path: the tracking input (/leader/joint_states, or joint_commands_ext from your
    # own node) -> joint_state_switch_node -> joint_commands -> joint_trajectory_bridge ->
    # so_arm_controller. The switch limits the speed of each step and freezes while
    # emergency_stop_active is true; the bridge clamps to the joint limits and resolves
    # self-collisions. tracking_manager_node's `tracking` service decides who is in control: MoveIt
    # or tracking. With a leader, leader_watchdog_node sends the
    # arm back to the rest pose (the switch's higher-priority `rest` input) while the leader is
    # tracked and stops publishing. The switch and bool_toggle_node take their parameters from
    # config/tracking.yaml only (no joystick inputs). bool_toggle_node is the e-stop:
    # it wraps the hardware's /emergency_stop service in an emergency_stop_toggle Trigger and
    # publishes emergency_stop_active, which the switch and the bridge both obey.
    with open(share('so_arm_control', 'config', 'controller_modes.yaml')) as stream:
        controller_modes = yaml.safe_load(stream)['modes']
    with open(share('so_arm_control', 'config', 'joint_trajectory_bridge.yaml')) as stream:
        bridge_params = yaml.safe_load(stream)['/**/joint_trajectory_bridge']['ros__parameters']
    bridge_joints = joint_names_for_variant(bridge_params['joint_names'], six_dof == 'true')
    user_config = [cfg('tracking_config')] if cfg('tracking_config') else []

    def tracking_nodes() -> list:
        use_sim = use_sim_time.lower() in ('true', '1')
        # The switch node is on while tracking. Its inputs, like teleop's gui/ik: your node's
        # `ext` (joint_commands_ext) is the fallback; with a leader, `leader` (selected with the
        # `use_leader` service, on at start-up) outranks it, and `rest`, while the watchdog says
        # the leader is lost, outranks both.
        switch_inputs = {
            'enabled_topic': 'tracking_active',
            'rest.topic': 'leader_rest_pose',
            'rest.status_topic': 'fallback_active',
        }
        inputs = ['rest', 'ext']
        if leader != 'false':
            switch_inputs.update(
                {
                    'leader.topic': '/leader/joint_states',
                    'leader.own_service': 'use_leader',
                    'initially_active': ['leader'] if use_leader else [''],
                }
            )
            inputs = ['rest', 'leader', 'ext']
        nodes = [
            Node(
                package='so_arm_control',
                executable='joint_state_switch_node',
                name='joint_state_switch_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'tracking.yaml'),
                    {
                        'inputs': inputs,
                        'joint_states_topic': 'joint_states',
                        'use_sim_time': use_sim,
                        **switch_inputs,
                    },
                    *user_config,
                ],
            ),
            Node(
                package='so_arm_bringup',
                executable='tracking_manager_node',
                name='tracking_manager_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'tracking.yaml'),
                    {
                        'moveit_controllers': controller_modes['moveit'],
                        'tracking_controllers': controller_modes['teleop'],
                        'initial_tracking': tracking,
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
                    share('so_arm_bringup', 'config', 'tracking.yaml'),
                    {'toggles': ['emergency_stop'], 'use_sim_time': use_sim},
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
                        'leader_enabled': leader != 'false',
                        'joint_names': bridge_joints,
                    },
                    *user_config,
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

    actions = [control(), moveit, *tracking_nodes()]
    if cfg('skills') == 'true':
        actions.append(
            Node(
                package='so_arm_bringup',
                executable='skill_server_node',
                name='skill_server_node',
                namespace=namespace,
                output='screen',
                parameters=[
                    share('so_arm_bringup', 'config', 'skills.yaml'),
                    {'use_sim_time': use_sim_time.lower() in ('true', '1')},
                ],
            )
        )
    if leader == 'local':
        # Scoped (GroupAction) so the leader's serial_port/model don't leak back to this arm.
        actions.append(
            GroupAction(
                [
                    include(
                        share('so_arm_bringup', 'launch', 'leader.launch.py'),
                        model=cfg('model'),
                        serial_port=cfg('leader_serial_port'),
                        use_sim_time=use_sim_time,
                    )
                ]
            )
        )
    return actions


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
                'leader',
                default_value='false',
                choices=list(LEADERS),
                description=(
                    'false or empty: no leader arm, MoveIt only. local: also start '
                    'leader.launch.py (read-only leader arm under /leader); remote: the leader '
                    'is started separately (this computer or another on the same network). '
                    'Either way the arm tracks it through so_arm_controller and the bridge '
                    'instead of MoveIt.'
                ),
            ),
            DeclareLaunchArgument(
                'tracking',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'true: start with the arm tracking joint positions (the leader arm, or your '
                    'own node on joint_commands_ext) instead of MoveIt. Change it while running '
                    'with the `tracking` SetBool service; false (default) = MoveIt plans and '
                    'executes.'
                ),
            ),
            DeclareLaunchArgument(
                'use_leader',
                default_value='true',
                choices=['true', 'false'],
                description=(
                    'Tracking source at start-up: true = the leader arm (needs leader:=local or '
                    'remote; ignored without one), false = your own node on joint_commands_ext. '
                    'Change it while tracking with the `use_leader` SetBool service.'
                ),
            ),
            DeclareLaunchArgument(
                'tracking_config',
                default_value='',
                description=(
                    'Path of a parameters YAML for the tracking stack (the external input, the '
                    'tracking manager, the leader watchdog); loaded after '
                    'config/tracking.yaml and config/leader_watchdog.yaml, so it only needs '
                    'the keys it changes.'
                ),
            ),
            DeclareLaunchArgument(
                'skills',
                default_value='false',
                choices=['true', 'false'],
                description=(
                    'Start the skill server: the pick, place, move_to_pose and gripper actions '
                    'and the check_pose, add_object and remove_object services '
                    '(so_arm_interfaces). It switches `tracking` off while it runs a request.'
                ),
            ),
            DeclareLaunchArgument(
                'leader_serial_port',
                default_value='',
                description='leader:=local only: serial port of the leader arm; empty = default.',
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
                    'Also start diagnostic_aggregator for the tracking diagnostics on '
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
