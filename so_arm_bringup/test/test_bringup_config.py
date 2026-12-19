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
        'moveit',
        'use_leader',
        'joy',
        'joy_teleop_config',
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
        assert "'leader'" not in output  # use_leader is the only leader flag
        assert not _follower_actions()['includes_leader_launch']

    def test_starts_in_moveit_mode_with_the_switches_and_the_joystick(self):
        result = _follower_actions()
        assert result['modes'] == ['moveit']  # teleop_manager_node swaps the controllers
        assert 'joint_state_switch_node' in result['nodes']  # leader or ext -> bridge
        assert 'teleop_manager_node' in result['nodes']
        assert 'bool_toggle_node' in result['nodes']  # e-stop, teleop and use_leader toggles
        assert 'leader_watchdog_node' in result['nodes']  # guards the leader and your node
        assert 'joy_teleop' in result['nodes']  # always running, in every mode

    def test_joy_teleop_always_runs(self):
        for arguments in ({}, {'moveit': 'false'}, {'moveit': 'false', 'use_leader': 'false'}):
            assert 'joy_teleop' in _follower_actions(**arguments)['nodes'], arguments

    def test_joy_node_starts_only_when_asked(self):
        assert 'joy_node' not in _follower_actions()['nodes']
        assert 'joy_node' in _follower_actions(joy='true')['nodes']

    def test_joy_teleop_config_is_loaded_after_the_default_for_both_joy_nodes(self):
        for node in ('joy_teleop', 'joy_node'):
            result = _follower_actions(joy='true', joy_teleop_config='/tmp/mine.yaml')
            files = [item for item in result['parameters'][node] if isinstance(item, str)]
            assert files[0].endswith('joy_teleop.yaml') and files[-1] == '/tmp/mine.yaml', node

    @pytest.mark.parametrize('six_dof', [False, True])
    def test_watchdog_receives_the_bridge_joint_list(self, six_dof):
        result = _follower_actions(**{'6dof': str(six_dof).lower()})
        overrides = result['parameters']['leader_watchdog_node']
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


class TestMoveitAndUseLeaderArguments:

    def test_defaults_start_with_moveit_in_control(self):
        result = _follower_actions()
        assert _dict_parameters(result, 'teleop_manager_node')['initial_moveit'] is True

    def test_moveit_false_starts_teleop_with_the_leader(self):
        result = _follower_actions(moveit='false')
        assert _dict_parameters(result, 'teleop_manager_node')['initial_moveit'] is False
        switch = _dict_parameters(result, 'joint_state_switch_node')
        assert switch['initial_use_leader'] is True
        assert switch['enabled_topic'] == 'moveit_active'
        assert switch['enabled_invert'] is True

    def test_use_leader_false_starts_with_your_own_node(self):
        result = _follower_actions(use_leader='false')
        assert _dict_parameters(result, 'joint_state_switch_node')['initial_use_leader'] is False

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


class TestJoystickYaml:
    """The buttons call Triggers that bool_toggle_node serves, and the sticks keep repeating."""

    def setup_method(self):
        self.joy = _load('joy_teleop.yaml')
        self.teleop = self.joy['joy_teleop']['ros__parameters']

    def test_every_button_calls_a_trigger_that_follower_yaml_serves(self):
        toggles = _load('follower.yaml')['bool_toggle_node']['ros__parameters']
        served = {
            value['trigger_service']
            for value in toggles.values()
            if isinstance(value, dict) and 'trigger_service' in value
        }
        called = {
            value['service_name']
            for value in self.teleop.values()
            if isinstance(value, dict) and value.get('type') == 'service'
        }
        assert called == served  # every toggle has a button, and no button calls a missing one

    def test_no_two_services_share_a_button(self):
        buttons = [
            tuple(value['buttons'])
            for value in self.teleop.values()
            if isinstance(value, dict) and value.get('type') == 'service'
        ]
        assert len(buttons) == len(set(buttons))

    def test_the_sticks_share_one_deadman_and_no_toggle_uses_it(self):
        deadman = self.teleop['teleop']['deadman_buttons']
        assert deadman == self.teleop['gripper_teleop']['deadman_buttons']
        for value in self.teleop.values():
            if isinstance(value, dict) and value.get('type') == 'service':
                assert not set(value['buttons']) & set(deadman)

    def test_joy_node_repeats_the_sticks_and_ignores_noise(self):
        params = self.joy['joy_node']['ros__parameters']
        assert params['autorepeat_rate'] > 0  # the IK integrates twist per message
        assert 0 < params['deadzone'] < 0.5


class TestTeleopYaml:

    def setup_method(self):
        self.cfg = _load('teleop.yaml')

    def test_ik_publishes_to_the_followers_external_input(self):
        """The follower's switch calls its input 'ext'; the node drives only while it is active."""
        params = self.cfg['teleop_ik_node']['ros__parameters']
        assert params['output_topic'] == 'joint_commands_ext'
        assert params['own_input_name'] == 'ext'
        assert params['output_topic'] == _load('follower.yaml')['joint_state_switch_node'][
            'ros__parameters'
        ]['ext.topic']

    def test_it_configures_only_the_ik_node(self):
        """The follower owns joy_teleop, the switch, the toggles and the visualizer."""
        assert set(self.cfg) == {'teleop_ik_node'}

    def test_teleop_ik_publish_rate_matches_control_yaml_update_rate(self):
        ik_rate = self.cfg['teleop_ik_node']['ros__parameters']['publish_rate']
        control_cfg = _load('control.yaml', _CTRL_CFG)
        update_rate = control_cfg['controller_manager']['ros__parameters']['update_rate']
        assert ik_rate == update_rate


class TestTargetVisualizerYaml:

    def setup_method(self):
        self.params = _load('target_visualizer.yaml')['target_visualizer_node']['ros__parameters']

    def test_modes_have_complete_settings(self):
        for mode in self.params['modes']:
            for key in ('status_topic', 'active_value', 'color'):
                assert f'{mode}.{key}' in self.params, f'{mode}.{key}'

    def test_it_follows_the_ik_target_and_falls_back_to_the_end_effector(self):
        assert self.params['target_frame'] == 'ik_target'
        assert self.params['end_effector_frame'] == 'end_effector_link'
        assert self.params['stale_after'] > 0

    def test_the_teleop_mode_reads_the_managers_status_topic(self):
        assert self.params['modes'] == ['estop', 'moveit', 'leader', 'ext']
        assert self.params['moveit.status_topic'] == 'moveit_active'
        assert self.params['leader.status_topic'] == self.params['ext.status_topic']
        assert self.params['leader.active_value'] is not self.params['ext.active_value']

    def test_colors_are_orange_yellow_cyan_and_red(self):
        assert self.params['moveit.color'][:3] == [1.0, 0.5, 0.0]
        assert self.params['leader.color'][:3] == [1.0, 1.0, 0.0]
        assert self.params['ext.color'][:3] == [0.0, 1.0, 1.0]
        assert self.params['estop.color'][:3] == [1.0, 0.0, 0.0]


class TestTeleopLaunchArgs:
    EXPECTED_ARGS = ['model', '6dof', 'pgripper', 'frame_prefix', 'namespace', 'use_sim_time']

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_bringup', 'teleop.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in teleop.launch.py"

    def test_it_starts_only_the_ik_node(self):
        path = Path(_PKG_SRC) / 'launch' / 'teleop.launch.py'
        spec = importlib.util.spec_from_file_location('teleop_launch', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        context = LaunchContext()
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.visit(context)
        names = []
        real_node = module.Node

        def capture(*args, **kwargs):
            names.append(kwargs.get('executable'))
            return real_node(*args, **kwargs)

        with patch.object(module, 'Node', capture):
            module.launch_setup(context)
        assert names == ['teleop_ik_node']


class TestFollowerStartsTheVisualizerInEveryMode:

    def test_it_runs_with_and_without_teleop(self):
        for arguments in ({}, {'moveit': 'false'}):
            result = _follower_actions(**arguments)
            assert 'target_visualizer_node' in result['nodes'], arguments

    @pytest.mark.parametrize('namespace, prefix', [('', ''), ('arm1', 'arm1/')])
    def test_its_frames_follow_the_namespace(self, namespace, prefix):
        result = _follower_actions(namespace=namespace)
        params = _dict_parameters(result, 'target_visualizer_node')
        assert params['parent_frame'] == f'{prefix}base_footprint'
        assert params['target_frame'] == f'{prefix}ik_target'
        assert params['end_effector_frame'] == f'{prefix}end_effector_link'
