"""Self-check for move_group.launch.py's link prefixing and SRDF merging (run: pytest test)."""
import importlib.util
import pathlib
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    'move_group_launch', pathlib.Path(__file__).parents[1] / 'launch' / 'move_group.launch.py')
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)

URDF = ('<robot><link name="base_link"/><link name="arm"/><joint name="base_link_joint">'
        '<parent link="base_link"/><child link="arm"/></joint></robot>')
SRDF = ('<robot><group name="manipulator"><chain base_link="base_link" tip_link="arm"/></group>'
        '<disable_collisions link1="base_link" link2="arm" reason="Adjacent"/></robot>')


def test_prefix_links_touches_links_not_joints():
    out = launch.prefix_links(URDF, 'leader/')
    assert '<link name="leader/base_link"' in out and '<link name="leader/arm"' in out
    assert '<parent link="leader/base_link"' in out and '<child link="leader/arm"' in out
    assert '<joint name="base_link_joint"' in out  # joint name untouched


def test_prefix_links_srdf():
    out = launch.prefix_links(SRDF, 'leader/')
    assert 'base_link="leader/base_link"' in out and 'tip_link="leader/arm"' in out
    assert 'link1="leader/base_link"' in out and 'link2="leader/arm"' in out
    assert 'name="manipulator"' in out


def test_empty_prefix_is_identity():
    assert launch.prefix_links(URDF, '') == URDF


def test_merge_srdf_inserts_before_close():
    out = launch.merge_srdf(SRDF, '<group name="gripper"/>')
    assert out.endswith('<group name="gripper"/></robot>')


def test_adjacent_pairs_follows_joints():
    assert launch.adjacent_pairs(URDF).strip() == (
        '<disable_collisions link1="base_link" link2="arm" reason="Adjacent" />')


def test_drop_unknown_links_keeps_only_known():
    srdf = ('<robot>\n  <disable_collisions link1="base_link" link2="arm" reason="x" />\n'
            '  <disable_collisions link1="base_link" link2="camera" reason="x" />\n</robot>')
    out = launch.drop_unknown_links(srdf, URDF)
    assert 'link2="arm"' in out and 'camera' not in out


MODES = {'modes': {
    'teleop': ['so_arm_controller'],
    'moveit': ['arm_trajectory_controller', 'gripper_controller'],
    'servo': ['forward_position_controller', 'gripper_controller'],
}}


@pytest.mark.parametrize('target, active', [
    ('teleop', ['so_arm_controller']),
    ('moveit', ['arm_trajectory_controller', 'gripper_controller']),
    ('servo', ['forward_position_controller', 'gripper_controller']),
])
def test_controller_transition_leaves_the_selected_mode_alone(target, active):
    states = {c: 'active' if c in active else 'inactive'
              for names in MODES['modes'].values() for c in names}
    assert launch.controller_transition(states, MODES, target) == ([], [])


def test_controller_transition_waits_for_required_controllers():
    assert launch.controller_transition({}, MODES, 'moveit') is None
    assert launch.controller_transition(
        {'arm_trajectory_controller': 'unconfigured', 'gripper_controller': 'inactive'},
        MODES, 'moveit') is None


def test_controller_transition_waits_for_the_always_active_controllers():
    modes = {**MODES, 'always': ['joint_state_broadcaster', 'sag_compensator']}
    states = {'so_arm_controller': 'active', 'arm_trajectory_controller': 'inactive',
              'gripper_controller': 'inactive', 'forward_position_controller': 'inactive',
              'joint_state_broadcaster': 'active', 'sag_compensator': 'inactive'}
    assert launch.controller_transition(states, modes, 'moveit') is None
    states['sag_compensator'] = 'active'
    assert launch.controller_transition(states, modes, 'moveit') == (
        ['arm_trajectory_controller', 'gripper_controller'], ['so_arm_controller'])


@pytest.mark.parametrize('failure', [None, 'unavailable', 'rejected', 'wrong_state'])
def test_controller_switch_waits_and_verifies_the_result(monkeypatch, failure):
    """Exercise the real switch helper against service doubles, including a false success."""
    import rclpy
    import rclpy.context
    import rclpy.executors

    current = {c: 'active' if c == 'so_arm_controller' else 'inactive'
               for names in MODES['modes'].values() for c in names}
    requests = []
    queries = []

    class Client:
        def __init__(self, name):
            self.name = name

        def wait_for_service(self, timeout_sec):
            return failure != 'unavailable'

        def call_async(self, request):
            future = Future()
            if self.name.endswith('list_controllers'):
                # First query sees loading in progress, then the configured active set.
                states = dict(current)
                if not queries:
                    states.pop('arm_trajectory_controller')
                queries.append(states)
                response = SimpleNamespace(controller=[
                    SimpleNamespace(name=n, state=s) for n, s in states.items()])
            else:
                requests.append(request)
                if failure not in ('rejected', 'wrong_state'):
                    current.update({c: 'active' for c in request.activate_controllers})
                    current.update({c: 'inactive' for c in request.deactivate_controllers})
                response = SimpleNamespace(ok=failure != 'rejected')
            future.set_result(response)
            return future

    node = SimpleNamespace(create_client=lambda service_type, name: Client(name),
                           destroy_client=lambda client: None, destroy_node=lambda: None)
    monkeypatch.setattr(rclpy.context, 'Context',
                        lambda: SimpleNamespace(try_shutdown=lambda: None))
    monkeypatch.setattr(rclpy.executors, 'SingleThreadedExecutor',
                        lambda **kwargs: SimpleNamespace(shutdown=lambda: None))
    monkeypatch.setattr(rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(rclpy, 'create_node', lambda *args, **kwargs: node)
    monkeypatch.setattr(rclpy, 'spin_once', lambda *args, **kwargs: None)
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', lambda *args, **kwargs: None)
    if failure:
        with pytest.raises((RuntimeError, TimeoutError)):
            launch.switch_controller_mode('/leader/controller_manager', MODES, 'moveit')
    else:
        launch.switch_controller_mode('/leader/controller_manager', MODES, 'moveit')
        assert current['arm_trajectory_controller'] == 'active'
        assert current['gripper_controller'] == 'active'
        assert current['so_arm_controller'] == 'inactive'
        assert requests[0].deactivate_controllers == ['so_arm_controller']
        assert requests[0].strictness == requests[0].STRICT


def test_list_controllers_is_asked_again_when_the_first_request_is_lost(monkeypatch):
    import rclpy
    import rclpy.context
    import rclpy.executors

    current = {c: 'active' if c in ('arm_trajectory_controller', 'gripper_controller')
               else 'inactive' for names in MODES['modes'].values() for c in names}
    calls = []

    class Client:
        def wait_for_service(self, timeout_sec):
            return True

        def call_async(self, request):
            future = Future()
            calls.append(future)
            if len(calls) > 1:  # the first request never gets a response
                future.set_result(SimpleNamespace(controller=[
                    SimpleNamespace(name=n, state=s) for n, s in current.items()]))
            return future

    created = []

    def create_client(service_type, name):
        created.append(name)
        return Client()

    node = SimpleNamespace(create_client=create_client,
                           destroy_client=lambda client: None, destroy_node=lambda: None)
    monkeypatch.setattr(rclpy.context, 'Context',
                        lambda: SimpleNamespace(try_shutdown=lambda: None))
    monkeypatch.setattr(rclpy.executors, 'SingleThreadedExecutor',
                        lambda **kwargs: SimpleNamespace(shutdown=lambda: None))
    monkeypatch.setattr(rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(rclpy, 'create_node', lambda *args, **kwargs: node)
    monkeypatch.setattr(rclpy, 'spin_once', lambda *args, **kwargs: None)
    monkeypatch.setattr(rclpy, 'spin_until_future_complete', lambda *args, **kwargs: None)
    launch.switch_controller_mode('/controller_manager', MODES, 'moveit', discover=1.0)
    assert len(calls) >= 2 and calls[0].cancelled()
    assert len(created) >= 2  # the retry went through a freshly created client


def test_each_kinematics_solver_has_a_config_naming_its_plugin():
    import pathlib

    import yaml

    config = pathlib.Path(__file__).parents[1] / 'config'
    plugins = {'pick_ik': 'pick_ik/PickIkPlugin', 'kdl': 'kdl_kinematics_plugin/KDLKinematicsPlugin'}
    for solver, plugin in plugins.items():
        loaded = yaml.safe_load((config / f'kinematics_{solver}.yaml').read_text())
        assert loaded['manipulator']['kinematics_solver'] == plugin, solver


def test_pick_ik_is_the_default_solver_and_kdl_the_fallback():
    argument = {a.name: a for a in launch.generate_launch_description().describe_sub_entities()
                if hasattr(a, 'name')}['kinematics_solver']
    assert argument.choices == ['pick_ik', 'kdl']
    assert ''.join(t.perform(None) for t in argument.default_value) == 'pick_ik'
