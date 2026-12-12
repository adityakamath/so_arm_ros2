#!/usr/bin/env python3
"""
Launch one arm with control, teleop, record/replay and an optional wrist camera.

Single-arm SO-ARM teleop bringup (was so_arm.launch.py): composes so_arm_control's
control.launch.py + teleop.launch.py with so_arm_bringup's own record_replay.launch.py and
(wrist_camera:=true + real hardware + wrist_camera_urdf:=true) wrist_camera.launch.py.
wrist_camera_urdf also gates the URDF-side mount/links, and disabling it implies no camera node
either. follower.launch.py is the MoveIt counterpart; the two are separate on purpose (the
leader arm belongs to that one only).
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import VALID_MODELS
import yaml


def generate_launch_description():
    # Match control.launch.py when use_mock is left empty: use the xacro YAML default.
    description_share = get_package_share_directory('so_arm_description')
    with open(f'{description_share}/config/urdf_config.yaml') as stream:
        mock_default = str(yaml.safe_load(stream).get('use_mock', False)).lower()

    model = LaunchConfiguration('model')
    six_dof = LaunchConfiguration('6dof')
    pgripper = LaunchConfiguration('pgripper')
    allow_unverified_hardware = LaunchConfiguration('allow_unverified_hardware')
    serial_port = LaunchConfiguration('serial_port')
    use_mock = LaunchConfiguration('use_mock')
    use_sim_time = LaunchConfiguration('use_sim_time')
    ros2_control_hardware_type = LaunchConfiguration('ros2_control_hardware_type')
    mujoco_headless = LaunchConfiguration('mujoco_headless')
    mujoco_arena = LaunchConfiguration('mujoco_arena')
    # Each included launch pushes the namespace itself and derives frame_prefix from it
    # in their launch files; passing it below, rather than pushing it here too, avoids
    # the doubled /ns/ns that parent-config inheritance would otherwise cause.
    namespace = LaunchConfiguration('namespace')
    frame_prefix = LaunchConfiguration('frame_prefix')
    replay_loops = LaunchConfiguration('replay_loops')
    wrist_camera = LaunchConfiguration('wrist_camera')
    wrist_camera_urdf = LaunchConfiguration('wrist_camera_urdf')

    pkg_ctrl = FindPackageShare('so_arm_control')
    pkg_bringup = FindPackageShare('so_arm_bringup')
    control_launch = PathJoinSubstitution([pkg_ctrl, 'launch', 'control.launch.py'])
    teleop_launch = PathJoinSubstitution([pkg_ctrl, 'launch', 'teleop.launch.py'])
    record_replay_launch = PathJoinSubstitution([pkg_bringup, 'launch', 'record_replay.launch.py'])
    wrist_camera_launch = PathJoinSubstitution([pkg_bringup, 'launch', 'wrist_camera.launch.py'])

    declared_arguments = [
        DeclareLaunchArgument('6dof', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('pgripper', default_value='false', choices=['true', 'false']),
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
            'replay_loops',
            default_value='',
            description=(
                "Override record_replay_node's replay_loops (0 = loop forever, N>0 = exactly "
                'N total passes); empty uses yaml value.'
            ),
        ),
        DeclareLaunchArgument(
            'wrist_camera',
            default_value='true',
            description=(
                'Launch wrist_camera_node (real hardware only). Set false if this arm has no '
                'wrist camera fitted, to skip it entirely rather than rely on its own '
                'no-camera-detected graceful exit. Forced off when wrist_camera_urdf is false.'
            ),
        ),
        DeclareLaunchArgument(
            'wrist_camera_urdf',
            default_value='true',
            description=(
                'so101 only: false omits the wrist camera mount/links/joints from '
                'robot_description, and also disables wrist_camera_node - no mount means no '
                'camera to talk to.'
            ),
        ),
    ]

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(control_launch),
        launch_arguments={
            'model': model,
            '6dof': six_dof,
            'pgripper': pgripper,
            'allow_unverified_hardware': allow_unverified_hardware,
            'serial_port': serial_port,
            'use_mock': use_mock,
            'use_sim_time': use_sim_time,
            'ros2_control_hardware_type': ros2_control_hardware_type,
            'mujoco_headless': mujoco_headless,
            'mujoco_arena': mujoco_arena,
            'frame_prefix': frame_prefix,
            'namespace': namespace,
            'wrist_camera_urdf': wrist_camera_urdf,
        }.items(),
    )
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch),
        launch_arguments={
            'model': model,
            '6dof': six_dof,
            'pgripper': pgripper,
            'use_sim_time': use_sim_time,
            'frame_prefix': frame_prefix,
            'namespace': namespace,
        }.items(),
    )
    record_replay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(record_replay_launch),
        launch_arguments={
            'model': model,
            '6dof': six_dof,
            'replay_loops': replay_loops,
            'use_sim_time': use_sim_time,
            'namespace': namespace,
        }.items(),
    )
    # Gated here, not in control.launch.py (a camera isn't control) - mock/mujoco has no camera.
    # Also requires wrist_camera_urdf:=true - no mount in the URDF means no camera to talk to.
    wrist_camera_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(wrist_camera_launch),
        launch_arguments={'namespace': namespace}.items(),
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    wrist_camera,
                    "' == 'true' and '",
                    ros2_control_hardware_type,
                    "' == 'real' and ('",
                    use_mock,
                    "' or '",
                    mock_default,
                    "').lower() not in ('true', '1') and '",
                    wrist_camera_urdf,
                    "' == 'true'",
                ]
            )
        ),
    )

    return LaunchDescription(
        [
            *declared_arguments,
            DeclareLaunchArgument(
                'namespace', default_value='', description='ROS namespace for this arm'
            ),
            control,
            teleop,
            record_replay,
            wrist_camera_node,
        ]
    )
