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
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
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


def test_six_dof_record_replay_joints_are_the_stock_ones_with_yaw():
    stock = _load('record_replay.yaml')['record_replay_node']['ros__parameters']['joint_names']
    overlay = _load('six_dof.yaml')['record_replay.yaml']['/**/record_replay_node']
    names = overlay['ros__parameters']['joint_names']
    roll = stock.index('wrist_roll_joint')
    assert names == [*stock[:roll], 'wrist_yaw_joint', *stock[roll:]]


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

        Must match bool_toggle_node's emergency_stop.publish_status_topic (follower.yaml - the
        follower starts bool_toggle_node, the e-stop).
        """
        toggle_cfg = _load('follower.yaml')
        toggle_params = toggle_cfg['bool_toggle_node']['ros__parameters']
        assert (
            self.params['estop_status_topic']
            == toggle_params['emergency_stop']['publish_status_topic']
        )

    def test_joint_names_include_gripper(self):
        """Gripper is replayed the same way as the arm - one joint_commands_ext message."""
        names = self.params['joint_names']
        assert isinstance(names, list) and len(names) == 6
        assert 'gripper_joint' in names

    def test_output_topic_matches_switch_input(self):
        """The follower's joint_state_switch_node takes replay on its external input."""
        follower_cfg = _load('follower.yaml')
        switch_topic = follower_cfg['joint_state_switch_node']['ros__parameters']['ext.topic']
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


# ── launch argument surface ───────────────────────────────────────────────────


class TestTeleopLaunchArgs:
    EXPECTED_ARGS = [
        'model',
        '6dof',
        'pgripper',
        'allow_unverified_hardware',
        'serial_port',
        'use_mock',
        'use_sim_time',
        'ros2_control_hardware_type',
        'mujoco_headless',
        'frame_prefix',
        'namespace',
        'wrist_camera',
        'wrist_camera_urdf',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'teleop.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in teleop.launch.py"

    def test_model_choices_restricted_to_supported_arms(self):
        output = _show_arguments('so_arm_bringup', 'teleop.launch.py')
        assert 'so100' in output
        assert 'so101' in output

    def test_starts_the_follower_with_the_joystick_as_the_source(self):
        import importlib.util

        from launch import LaunchContext
        from launch.actions import IncludeLaunchDescription
        from launch.utilities import perform_substitutions

        path = os.path.join(_PKG_SRC, 'launch', 'teleop.launch.py')
        spec = importlib.util.spec_from_file_location('teleop_launch', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = LaunchContext()
        follower = [
            action
            for action in module.generate_launch_description().entities
            if isinstance(action, IncludeLaunchDescription)
            and 'follower.launch.py' in str(action.launch_description_source.location)
        ]
        assert len(follower) == 1
        passed = {
            key: value if isinstance(value, str) else perform_substitutions(context, value)
            for key, value in follower[0].launch_arguments
            if key in ('teleop', 'autonomous', 'debug', 'use_leader')
        }
        assert passed == {
            'teleop': 'true',
            'autonomous': 'false',
            'debug': 'false',
            'use_leader': 'false',
        }


def _follower_actions(**arguments):
    """
    Return what follower.launch.py sets up for the given launch arguments.

    The dict has: nodes (executables), modes (the control launch's controller_mode) and the
    nodes' parameters.
    """
    path = Path(_PKG_SRC) / 'launch' / 'follower.launch.py'
    spec = importlib.util.spec_from_file_location('follower_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
    context.launch_configurations.update(arguments)
    names = []
    parameters = {}
    real_node = module.Node

    def capture(*args, **kwargs):
        names.append(kwargs.get('executable'))
        parameters[kwargs.get('executable')] = kwargs.get('parameters', [])
        return real_node(*args, **kwargs)

    def resolve(value):
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    with patch.object(module, 'Node', capture):
        actions = module.launch_setup(context)
    modes = []
    for action in actions:
        if not isinstance(action, IncludeLaunchDescription):
            continue
        arguments = {resolve(key): value for key, value in action.launch_arguments}
        if 'controller_mode' in arguments:  # only the control stack takes one
            modes.append(resolve(arguments['controller_mode']))
    return {
        'nodes': names,
        'modes': modes,
        'parameters': parameters,
        # No launch file of the leader is included: it is always started separately.
        'includes_leader_launch': any(
            isinstance(a, IncludeLaunchDescription)
            and 'leader.launch.py' in str(a.launch_description_source.location)
            for a in actions
        ),
    }


class TestFollowerLaunchArgs:
    EXPECTED_ARGS = [
        'model',
        '6dof',
        'pgripper',
        'allow_unverified_hardware',
        'serial_port',
        'use_mock',
        'use_sim_time',
        'ros2_control_hardware_type',
        'mujoco_headless',
        'frame_prefix',
        'namespace',
        'wrist_camera',
        'wrist_camera_urdf',
        'kinematics_solver',
        'teleop',
        'autonomous',
        'use_leader',
        'debug',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'follower.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in follower.launch.py"

    def test_no_teleop_only_args(self):
        # Joystick teleop and record/replay are the separate teleop.launch.py.
        output = _show_arguments('so_arm_bringup', 'follower.launch.py')
        assert 'replay_loops' not in output
        assert "'mode':" not in output

    def test_the_leader_is_always_started_separately(self):
        output = _show_arguments('so_arm_bringup', 'follower.launch.py')
        assert "'leader_serial_port'" not in output
        assert "'leader'" not in output  # no leader argument: nothing to start or refuse
        assert not _follower_actions()['includes_leader_launch']

    def test_starts_in_moveit_mode_with_the_switches_and_the_joystick(self):
        result = _follower_actions()
        assert result['modes'] == ['moveit']  # teleop_manager_node swaps the controllers
        assert 'joint_state_switch_node' in result['nodes']  # the four sources -> bridge
        assert 'teleop_manager_node' in result['nodes']
        assert 'bool_toggle_node' in result['nodes']  # e-stop and the Trigger toggles
        assert 'source_watchdog_node' in result['nodes']  # guards the chosen source
        assert 'joy_teleop' in result['nodes']  # always running, in every mode

    def test_joy_teleop_always_runs(self):
        for arguments in ({}, {'teleop': 'true'}, {'teleop': 'true', 'autonomous': 'true'}):
            assert 'joy_teleop' in _follower_actions(**arguments)['nodes'], arguments

    @pytest.mark.parametrize('six_dof', [False, True])
    def test_watchdog_receives_the_bridge_joint_list(self, six_dof):
        result = _follower_actions(**{'6dof': str(six_dof).lower()})
        overrides = result['parameters']['source_watchdog_node']
        watchdog_joints = next(item['joint_names'] for item in overrides
                               if isinstance(item, dict) and 'joint_names' in item)
        bridge = _load('joint_trajectory_bridge.yaml', _CTRL_CFG)
        expected = list(bridge['joint_trajectory_bridge']['ros__parameters']['joint_names'])
        if six_dof:
            expected.insert(expected.index('wrist_roll_joint'), 'wrist_yaw_joint')
        assert watchdog_joints == expected

    def test_the_follower_always_starts_at_rest(self):
        output = _show_arguments('so_arm_bringup', 'follower.launch.py')
        assert 'leader_wait' not in output and 'initial_positions' not in output


class TestLeaderLaunchArgs:
    EXPECTED_ARGS = ['model', 'serial_port', 'use_sim_time']

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'leader.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in leader.launch.py"

    def test_leader_cannot_be_mocked(self):
        # Only the follower can be mocked; the leader is always real hardware.
        assert 'use_mock' not in _show_arguments('so_arm_bringup', 'leader.launch.py')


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


@pytest.mark.parametrize('launch_file', ['follower'])  # teleop.launch.py includes it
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
        ('so_arm_bringup', 'follower'),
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


class TestTrackingConfig:

    def test_defaults_exist_and_name_the_teleop_topic_and_cap(self):
        config = yaml.safe_load((Path(_PKG_SRC) / 'config' / 'follower.yaml').read_text())
        switch = config['/**/joint_state_switch_node']['ros__parameters']
        assert switch['ext.topic'] == 'joint_commands_ext'
        assert switch['ext.max_velocity'] >= 0.0
        assert '/**/teleop_manager_node' in config

    def test_leader_and_external_default_speed_caps_match(self):
        config = _load('follower.yaml')['joint_state_switch_node']['ros__parameters']
        assert config['leader.max_velocity'] == config['ext.max_velocity'] > 0.0

    def test_follower_config_argument_exists(self):
        assert 'follower_config' in _show_arguments('so_arm_bringup', 'follower.launch.py')


def _dict_parameters(result, executable):
    merged = {}
    for item in result['parameters'][executable]:
        if isinstance(item, dict):
            merged.update(item)
    return merged


class TestTeleopAndSourceSwitchArguments:

    def test_defaults_start_with_moveit_in_control(self):
        result = _follower_actions()
        assert _dict_parameters(result, 'teleop_manager_node')['initial_teleop'] is False

    def test_teleop_true_starts_teleop(self):
        result = _follower_actions(teleop='true')
        assert _dict_parameters(result, 'teleop_manager_node')['initial_teleop'] is True

    def test_the_source_switches_start_with_the_leader_by_default(self):
        switch = _dict_parameters(_follower_actions(), 'joint_state_switch_node')
        assert switch['initial_autonomous'] is False
        assert switch['initial_use_leader'] is True
        assert switch['initial_debug'] is False

    @pytest.mark.parametrize('name', ['autonomous', 'use_leader', 'debug'])
    def test_each_switch_argument_sets_its_start_value(self, name):
        for value in ('true', 'false'):
            result = _follower_actions(**{name: value})
            switch = _dict_parameters(result, 'joint_state_switch_node')
            assert switch[f'initial_{name}'] is (value == 'true')

    def test_the_switch_has_the_four_sources_and_the_rest_override(self):
        switch = _dict_parameters(_follower_actions(), 'joint_state_switch_node')
        assert switch['inputs'] == ['rest', 'leader', 'joystick', 'ext', 'debug']

    def test_rviz_is_not_a_follower_argument(self):
        assert "'rviz'" not in _show_arguments('so_arm_bringup', 'follower.launch.py')


class TestVizLaunch:

    def test_viz_starts_only_rviz(self):
        path = Path(_PKG_SRC) / 'launch' / 'viz.launch.py'
        spec = importlib.util.spec_from_file_location('viz_launch', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        include = next(
            e
            for e in module.generate_launch_description().entities
            if isinstance(e, IncludeLaunchDescription)
        )
        arguments = {k: v for k, v in include.launch_arguments if isinstance(v, str)}
        assert arguments == {'move_group': 'false'}
        shown = _show_arguments('so_arm_bringup', 'viz.launch.py')
        assert "'rviz'" in shown and "'foxglove'" in shown
