"""Self-check for move_group.launch.py's link prefixing and SRDF merging (run: pytest test)."""

import importlib.util
import pathlib
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml

spec = importlib.util.spec_from_file_location(
    'move_group_launch', pathlib.Path(__file__).parents[1] / 'launch' / 'move_group.launch.py'
)
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)

URDF = (
    '<robot><link name="base_link"/><link name="arm"/><joint name="base_link_joint">'
    '<parent link="base_link"/><child link="arm"/></joint></robot>'
)
SRDF = (
    '<robot><group name="manipulator"><chain base_link="base_link" tip_link="arm"/></group>'
    '<disable_collisions link1="base_link" link2="arm" reason="Adjacent"/></robot>'
)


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


def test_prefix_links_accepts_single_quotes_and_reordered_attributes():
    out = launch.prefix_links(
        "<robot><link other='x' name='base'/><joint name='j'>"
        "<parent link='base'/></joint></robot>",
        'arm/',
    )
    root = ET.fromstring(out)
    assert root.find('link').get('name') == 'arm/base'
    assert root.find('joint').get('name') == 'j'


def test_srdf_filters_and_deduplicates_collision_extras(monkeypatch):
    from so_arm_control.utilities import self_collision_checker

    class Checker:
        checked_pairs = [('base_link', 'arm')]
        _link_models = {'base_link': None, 'arm': None}

        def __init__(self, urdf):
            pass

    monkeypatch.setattr(self_collision_checker, 'SelfCollisionChecker', Checker)
    extras = (
        '<group name="gripper"/>\n'
        '        <group_state name="home" group="manipulator"><joint '
        'name="wrist_roll_joint" value="0"/></group_state>\n'
        '        <disable_collisions link1="arm" link2="base_link" reason="Never"/>\n'
        '        <disable_collisions link1="arm" link2="camera" reason="Never"/>'
    )
    root = ET.fromstring(launch.build_srdf(URDF, extras, 'so101', True))
    assert root.find("group[@name='gripper']") is not None
    assert root.find("group_state/joint[@name='wrist_yaw_joint']").get('value') == '0'
    exclusions = root.findall('disable_collisions')
    assert len(exclusions) == 1
    assert exclusions[0].attrib == {'link1': 'base_link', 'link2': 'arm', 'reason': 'Adjacent'}


def test_each_kinematics_solver_has_a_config_naming_its_plugin():
    import pathlib

    import yaml

    config = pathlib.Path(__file__).parents[1] / 'config'
    plugins = {
        'pick_ik': 'pick_ik/PickIkPlugin',
        'kdl': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
    }
    for solver, plugin in plugins.items():
        loaded = yaml.safe_load((config / f'kinematics_{solver}.yaml').read_text())
        assert loaded['manipulator']['kinematics_solver'] == plugin, solver


def test_pick_ik_is_the_default_solver_and_kdl_the_fallback():
    argument = {
        a.name: a
        for a in launch.generate_launch_description().describe_sub_entities()
        if hasattr(a, 'name')
    }['kinematics_solver']
    assert argument.choices == ['pick_ik', 'kdl']
    assert ''.join(t.perform(None) for t in argument.default_value) == 'pick_ik'


@pytest.mark.parametrize(
    'parent,namespace,expected',
    [
        ('', '', ''),
        ('', 'arm1', '/arm1'),
        ('/fleet', 'arm1', '/fleet/arm1'),
        ('/fleet', '', '/fleet'),
    ],
)
def test_rviz_uses_the_effective_ros_namespace(parent, namespace, expected, monkeypatch):
    context = LaunchContext()
    for action in launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.visit(context)
    context.launch_configurations.update(ros_namespace=parent, namespace=namespace)
    # This test checks composition, not collision geometry (covered in test_moveit_config).
    monkeypatch.setattr(launch, 'build_srdf', lambda *args: SRDF)
    nodes = []
    monkeypatch.setattr(launch, 'Node', lambda **kwargs: nodes.append(kwargs))
    launch.launch_setup(context)
    rviz = next(node for node in nodes if node['package'] == 'rviz2')
    path = pathlib.Path(rviz['arguments'][-1])
    try:
        config = yaml.safe_load(path.read_text())
    finally:
        path.unlink()
    display = next(
        display
        for display in config['Visualization Manager']['Displays']
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning'
    )
    assert display.get('Move Group Namespace', '') == expected
    if expected:
        assert display['Planning Scene Topic'] == expected + '/monitored_planning_scene'
        assert display['Planned Path']['Trajectory Topic'] == expected + '/display_planned_path'
