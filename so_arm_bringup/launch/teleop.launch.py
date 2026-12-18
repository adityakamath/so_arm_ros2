"""
Launch one arm with joystick IK teleop: the follower in teleop mode plus the joystick IK nodes.

Single-arm SO-ARM teleop bringup in one command. It composes so_arm_bringup's follower.launch.py
(teleop:=true, with the joystick as the writing source: autonomous:=false debug:=false
use_leader:=false) with so_arm_control's teleop.launch.py. The follower does the control, the droop
compensation, the wrist camera, the always-running joy_teleop (its buttons switch modes and
sources) and the writing to the hardware, the mock or MuJoCo; the teleop nodes publish joint
positions on joint_commands_joystick, the follower's joystick source. Both can also be started in
two terminals: follower.launch.py with those arguments, then so_arm_control's teleop.launch.py.

Needs MoveIt installed (follower.launch.py starts it); the arm is under MoveIt's control until
teleop starts. Record/replay is the separate record_replay.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from so_arm_control.utilities import VALID_MODELS


def generate_launch_description():
    model = LaunchConfiguration('model')
    six_dof = LaunchConfiguration('6dof')
    pgripper = LaunchConfiguration('pgripper')
    use_sim_time = LaunchConfiguration('use_sim_time')
    frame_prefix = LaunchConfiguration('frame_prefix')
    namespace = LaunchConfiguration('namespace')

    follower_launch = PathJoinSubstitution(
        [FindPackageShare('so_arm_bringup'), 'launch', 'follower.launch.py']
    )
    teleop_launch = PathJoinSubstitution(
        [FindPackageShare('so_arm_control'), 'launch', 'teleop.launch.py']
    )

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
                'robot_description, and also disables wrist_camera_node - no mount means no '
                'camera to talk to.'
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
            'wrist_camera',
            default_value='true',
            description=(
                'Launch wrist_camera_node (real hardware only). Set false if this arm has no '
                'wrist camera fitted, to skip it entirely rather than rely on its own '
                'no-camera-detected graceful exit. Forced off when wrist_camera_urdf is false.'
            ),
        ),
    ]

    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(follower_launch),
        launch_arguments={
            'teleop': 'true',
            'autonomous': 'false',
            'debug': 'false',
            'use_leader': 'false',
            'model': model,
            '6dof': six_dof,
            'pgripper': pgripper,
            'allow_unverified_hardware': LaunchConfiguration('allow_unverified_hardware'),
            'serial_port': LaunchConfiguration('serial_port'),
            'use_mock': LaunchConfiguration('use_mock'),
            'use_sim_time': use_sim_time,
            'ros2_control_hardware_type': LaunchConfiguration('ros2_control_hardware_type'),
            'mujoco_headless': LaunchConfiguration('mujoco_headless'),
            'mujoco_arena': LaunchConfiguration('mujoco_arena'),
            'frame_prefix': frame_prefix,
            'namespace': namespace,
            'wrist_camera_urdf': LaunchConfiguration('wrist_camera_urdf'),
            'wrist_camera': LaunchConfiguration('wrist_camera'),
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

    return LaunchDescription([*declared_arguments, follower, teleop])
