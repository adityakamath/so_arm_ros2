#!/usr/bin/env python3
"""
Validate bringup configuration files and declared launch arguments.

Tests for so_arm_bringup config files and launch argument surface: config tests validate
YAML structure/required keys, launch tests use `ros2 launch --show-arguments`. record_replay
moved here from so_arm_control since it neither controls nor calibrates the robot.
"""

import importlib.util
import os
from pathlib import Path
import subprocess

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import pytest
import yaml

# Resolve source package root (works with both symlink-install and regular install).
_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_CFG = os.path.join(_PKG_SRC, 'config')
# so_arm_control is a sibling package under the same so_arm_ros2 source tree - some
# record_replay.yaml assertions cross-check against its teleop.yaml.
_CTRL_CFG = os.path.join(os.path.dirname(_PKG_SRC), 'so_arm_control', 'config')


def _load(name, cfg_dir=_CFG):
    """Load a config yaml, stripping node names' leading '/**/' wildcard-namespace prefix."""
    with open(os.path.join(cfg_dir, name)) as f:
        raw = yaml.safe_load(f)
    return {key.removeprefix('/**/'): value for key, value in raw.items()}


def _show_arguments(package, launch_file):
    result = subprocess.run(
        ['ros2', 'launch', '--show-arguments', package, launch_file],
        capture_output=True,
        text=True,
        timeout=30,
    )
    return result.stdout + result.stderr


# ── record_replay.yaml ─────────────────────────────────────────────────────────


class TestRecordReplayYaml:

    def setup_method(self):
        self.cfg = _load('record_replay.yaml')
        self.params = self.cfg['record_replay_node']['ros__parameters']

    def test_required_keys_present(self):
        for key in (
            'recordings_dir',
            'joint_states_topic',
            'state_interfaces_topic',
            'tf_topic',
            'estop_status_topic',
            'output_topic',
            'joint_names',
            'publish_rate',
            'replay_loops',
        ):
            assert key in self.params, f"Missing key '{key}' in record_replay.yaml"

    def test_topics_are_relative_for_namespace_support(self):
        for key in (
            'joint_states_topic',
            'state_interfaces_topic',
            'tf_topic',
            'estop_status_topic',
            'output_topic',
        ):
            assert not self.params[key].startswith('/'), f"'{key}' must not be absolute"

    def test_topics_match_broadcaster_output(self):
        assert self.params['joint_states_topic'] == 'joint_states'
        assert self.params['state_interfaces_topic'] == 'state_interfaces_broadcaster'

    def test_estop_status_topic_matches_bool_toggle_publish(self):
        """
        Check that replay observes the emergency-stop status published by the toggle node.

        Must match bool_toggle_node's emergency_stop.publish_status_topic (so_arm_control's
        teleop.yaml - bool_toggle_node stays there, it's control-adjacent (e-stop).
        """
        toggle_cfg = _load('teleop.yaml', cfg_dir=_CTRL_CFG)
        toggle_params = toggle_cfg['bool_toggle_node']['ros__parameters']
        assert (
            self.params['estop_status_topic']
            == toggle_params['emergency_stop']['publish_status_topic']
        )

    def test_joint_names_include_gripper(self):
        """Gripper is replayed the same way as the arm - one joint_commands_replay message."""
        names = self.params['joint_names']
        assert isinstance(names, list) and len(names) == 6
        assert 'gripper_joint' in names

    def test_output_topic_matches_switch_input(self):
        """joint_state_switch_node (so_arm_control) is the consumer on the other end."""
        teleop_cfg = _load('teleop.yaml', cfg_dir=_CTRL_CFG)
        switch_topic = teleop_cfg['joint_state_switch_node']['ros__parameters']['replay.topic']
        assert self.params['output_topic'] == switch_topic

    def test_publish_rate_matches_control_yaml_update_rate(self):
        control_cfg = _load('control.yaml', cfg_dir=_CTRL_CFG)
        update_rate = control_cfg['controller_manager']['ros__parameters']['update_rate']
        assert self.params['publish_rate'] == update_rate

    def test_recordings_dir_points_at_own_package(self):
        """
        Check that recordings use the bringup package's source directory.

        The node moved packages - its default recordings_dir must point at its own share
        dir (so_arm_bringup), not the old so_arm_control location it used to write into.
        """
        assert self.params['recordings_dir'] == 'src://so_arm_ros2/so_arm_bringup/recordings'


# ── leader_teleop.yaml / leader_record_replay.yaml ────────────────────────────


class TestLeaderOverrideYamls:
    """
    Validate leader launch-argument overrides rather than ROS parameter files.

    These are launch-argument overrides (see leader_follower.launch.py's
    _load_launch_arg_overrides), not ROS params files - no '/**/' prefix to strip.
    """

    def test_leader_teleop_yaml_only_has_frame_prefix(self):
        with open(os.path.join(_CFG, 'leader_teleop.yaml')) as f:
            overrides = yaml.safe_load(f)
        assert overrides == {'frame_prefix': 'leader/'}

    def test_leader_record_replay_yaml_redirects_to_follower(self):
        with open(os.path.join(_CFG, 'leader_record_replay.yaml')) as f:
            overrides = yaml.safe_load(f)
        assert overrides['record_replay_output_topic'] == '/follower/joint_commands_replay'
        assert overrides['record_replay_estop_status_topic'] == '/follower/emergency_stop_active'


# ── launch argument surface ───────────────────────────────────────────────────


class TestTeleopLaunchArgs:
    EXPECTED_ARGS = [
        'model',
        '6dof',
        'serial_port',
        'use_mock',
        'use_sim_time',
        'ros2_control_hardware_type',
        'mujoco_headless',
        'frame_prefix',
        'namespace',
        'wrist_camera',
        'wrist_camera_urdf',
        'replay_loops',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'teleop.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in teleop.launch.py"

    def test_model_choices_restricted_to_supported_arms(self):
        output = _show_arguments('so_arm_bringup', 'teleop.launch.py')
        assert 'so100' in output
        assert 'so101' in output


class TestMoveitLaunchArgs:
    EXPECTED_ARGS = [
        'model',
        '6dof',
        'serial_port',
        'use_mock',
        'use_sim_time',
        'ros2_control_hardware_type',
        'mujoco_headless',
        'frame_prefix',
        'namespace',
        'wrist_camera',
        'wrist_camera_urdf',
        'servo',
        'rviz',
        'kinematics_solver',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'moveit.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in moveit.launch.py"

    def test_no_teleop_only_args(self):
        # No teleop or record/replay in the MoveIt bringup, so nothing to configure for them.
        assert 'replay_loops' not in _show_arguments('so_arm_bringup', 'moveit.launch.py')


class TestRecordReplayLaunchArgs:
    EXPECTED_ARGS = [
        'recordings_dir',
        'record_replay_output_topic',
        'record_replay_estop_status_topic',
        'replay_loops',
        'namespace',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'record_replay.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in record_replay.launch.py"


class TestWristCameraLaunchArgs:
    EXPECTED_ARGS = ['index_or_path', 'camera_info_url', 'namespace']

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'wrist_camera.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in wrist_camera.launch.py"


@pytest.mark.parametrize('launch_file', ['teleop', 'moveit'])
@pytest.mark.parametrize('mock_default', [False, True])
@pytest.mark.parametrize(
    'mock,hardware,mount,enabled,expected',
    [
        ('false', 'real', 'true', 'true', True),
        ('true', 'real', 'true', 'true', False),
        ('1', 'real', 'true', 'true', False),
        ('', 'real', 'true', 'true', None),
        ('false', 'mujoco', 'true', 'true', False),
        ('false', 'real', 'false', 'true', False),
        ('false', 'real', 'true', 'false', False),
    ],
)
def test_camera_only_starts_for_real_arm(
    launch_file, mock_default, mock, hardware, mount, enabled, expected, monkeypatch
):
    path = Path(_PKG_SRC) / 'launch' / f'{launch_file}.launch.py'
    spec = importlib.util.spec_from_file_location('bringup_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Exercise an edited YAML default as well as an explicit launch override.
    monkeypatch.setattr(module.yaml, 'safe_load', lambda stream: {'use_mock': mock_default})
    ld = module.generate_launch_description()
    context = LaunchContext()
    for action in ld.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
    context.launch_configurations.update(
        use_mock=mock,
        ros2_control_hardware_type=hardware,
        wrist_camera_urdf=mount,
        wrist_camera=enabled,
    )
    camera = next(
        action
        for action in ld.entities
        if isinstance(action, IncludeLaunchDescription)
        and 'wrist_camera.launch.py' in action.launch_description_source.location
    )
    assert camera.condition.evaluate(context) == (
        not mock_default if expected is None else expected
    )


@pytest.mark.parametrize(
    'package,filename',
    [
        ('so_arm_control', 'control'),
        ('so_arm_bringup', 'teleop'),
        ('so_arm_bringup', 'moveit'),
        ('so_arm_bringup', 'leader_follower'),
    ],
)
@pytest.mark.parametrize('hardware', ['real', 'mujoco'])
def test_clock_default_follows_selected_hardware(package, filename, hardware):
    path = Path(_PKG_SRC).parent / package / 'launch' / f'{filename}.launch.py'
    spec = importlib.util.spec_from_file_location('clock_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(
        ros2_control_hardware_type=hardware, leader_ros2_control_hardware_type=hardware
    )
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
    assert (context.launch_configurations['use_sim_time'].lower() == 'true') == (
        hardware == 'mujoco'
    )
