"""
Validate generated SRDF names, states, joint limits and collision exclusions.

Static checks of the SRDF MoveIt loads - the SRDF generated from the URDF, this package's extras
and the launch file's adjacent-pair entries, merged exactly as move_group.launch.py does - for
every model, and for the SO101 with and without the wrist camera. No MoveIt or ROS graph needed.

They catch what would otherwise only show up as MoveIt refusing to plan: a name the URDF doesn't
have, a named state outside the joint limits, or a link pair still enabled that touches in a pose
the arm starts from or is sent to (FCL contact in the start state is a planning failure).
Run on its own (python-fcl and pinocchio can't share a process).
"""

import importlib.util
import itertools
import pathlib
import re
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import numpy as np
import pytest

fcl = pytest.importorskip('fcl')

from _moveit_support import JOINT_GOAL  # noqa: E402, I100 - requires the FCL guard above
from so_arm_control.utilities.self_collision_checker import SelfCollisionChecker  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    'move_group_launch', pathlib.Path(__file__).parents[1] / 'launch' / 'move_group.launch.py'
)
launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(launch)

CASES = [
    ('so101', 'true', 'false'),
    ('so101', 'false', 'false'),
    ('so100', 'true', 'false'),
    ('so101', 'true', 'true'),
    ('so101', 'false', 'true'),
]


class Case:
    """One model's URDF and the SRDF MoveIt would be given for it."""

    def __init__(self, model, camera, six_dof='false', pgripper='false'):
        self.model = model
        self.six_dof = six_dof == 'true'
        context = LaunchContext()
        for action in launch.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        context.launch_configurations.update(
            {
                'model': model,
                '6dof': six_dof,
                'pgripper': pgripper,
                'wrist_camera_urdf': camera,
            }
        )
        nodes = []
        real_node = launch.Node

        def capture(*args, **kwargs):
            nodes.append(kwargs)
            return real_node(*args, **kwargs)

        with patch.object(launch, 'Node', capture):
            launch.launch_setup(context)  # construct only; never start MoveIt or hardware
        planner = next(node for node in nodes if node['package'] == 'moveit_ros_move_group')
        self.urdf = planner['parameters'][0]['robot_description']
        self.srdf = planner['parameters'][1]['robot_description_semantic']
        self.urdf_root, self.srdf_root = ET.fromstring(self.urdf), ET.fromstring(self.srdf)
        self.links = {x.get('name') for x in self.urdf_root.findall('link')}
        self.joints = {x.get('name'): x for x in self.urdf_root.findall('joint')}
        self.disabled = {
            frozenset(m)
            for m in re.findall(r'<disable_collisions link1="([^"]+)" link2="([^"]+)"', self.srdf)
        }
        self.checker = SelfCollisionChecker(self.urdf)
        self.states = {
            s.get('name'): {j.get('name'): float(j.get('value')) for j in s.findall('joint')}
            for s in self.srdf_root.findall('group_state')
        }
        self.state_groups = {
            s.get('name'): s.get('group') for s in self.srdf_root.findall('group_state')
        }

    def limits(self, joint):
        limit = self.joints[joint].find('limit')
        return float(limit.get('lower')), float(limit.get('upper'))

    def closest_enabled_pair(self, pose):
        """(distance in m, link_a, link_b) of the closest link pair MoveIt still checks."""
        objects = self.checker._link_objects
        transforms = self.checker._forward_kinematics(pose)
        for link, obj in objects.items():
            obj.setTransform(fcl.Transform(*transforms[link]))
        links = list(objects)
        # fmt: off
        return min(
            (
                fcl.distance(objects[a], objects[b], fcl.DistanceRequest(), fcl.DistanceResult()),
                a,
                b,
            )
            for i, a in enumerate(links)
            for b in links[i + 1:]
            if frozenset((a, b)) not in self.disabled
        )
        # fmt: on

    def raw_contact(self, pose, pair):
        """Contact/depth without the checker's pair filtering or penetration tolerance."""
        transforms = self.checker._forward_kinematics(pose)
        objects = self.checker._link_objects
        for link in pair:
            objects[link].setTransform(fcl.Transform(*transforms[link]))
        result = fcl.CollisionResult()
        fcl.collide(
            *(objects[link] for link in pair),
            fcl.CollisionRequest(enable_contact=True, num_max_contacts=100),
            result,
        )
        return result.is_collision, max(
            (c.penetration_depth for c in result.contacts), default=0.0
        )


_cases = {}


def _case(model, camera, six_dof='false'):
    key = (model, camera, six_dof)
    if key not in _cases:
        _cases[key] = Case(*key)
    return _cases[key]


@pytest.fixture(
    scope='module', params=CASES, ids=[f'{m}-camera_{c}-6dof_{s}' for m, c, s in CASES]
)
def case(request):
    return _case(*request.param)


SO101_CASES = [c for c in CASES if c[0] == 'so101']


@pytest.fixture(
    scope='module', params=SO101_CASES, ids=[f'{m}-camera_{c}-6dof_{s}' for m, c, s in SO101_CASES]
)
def so101_case(request):
    return _case(*request.param)


def test_srdf_names_only_links_and_joints_the_urdf_has(case):
    for entry in case.srdf_root.findall('disable_collisions'):
        assert {entry.get('link1'), entry.get('link2')} <= case.links, entry.attrib
    for group in case.srdf_root.findall('group'):
        for chain in group.findall('chain'):
            assert {chain.get('base_link'), chain.get('tip_link')} <= case.links
        for joint in group.findall('joint'):
            assert joint.get('name') in case.joints, joint.attrib
    assert case.srdf_root.find('end_effector').get('parent_link') in case.links


def test_named_states_and_the_launch_tests_joint_goal_are_within_the_joint_limits(case):
    assert case.states, 'no named states'
    for name, joints in {**case.states, 'joint goal': JOINT_GOAL}.items():
        for joint, value in joints.items():
            lower, upper = case.limits(joint)
            assert lower <= value <= upper, f'{name}: {joint}={value} outside [{lower}, {upper}]'


def test_no_enabled_link_pair_touches_in_any_pose_the_arm_starts_from_or_goes_to(case):
    poses = {'all-zeros (the mock start pose)': {}, 'joint goal': JOINT_GOAL}
    poses.update({f'named state {name!r}': joints for name, joints in case.states.items()})
    for arm, joints in case.states.items():
        if case.state_groups[arm] != 'manipulator':
            continue
        for gripper, grip in case.states.items():
            if case.state_groups[gripper] == 'gripper':
                poses[f'{arm} with gripper {gripper}'] = joints | grip
    for name, pose in poses.items():
        distance, a, b = case.closest_enabled_pair(pose)
        assert distance > 0, f'{name}: {a} touches {b} (MoveIt would refuse planning)'


def test_non_adjacent_exclusions_are_only_the_audited_model_exceptions(case):
    """A pair touching at the reference pose must not silently become a new exemption."""
    adjacent = {frozenset((j['parent'], j['child'])) for j in case.checker._joints.values()}
    expected = set() if case.model == 'so101' else {frozenset(('base_link', 'upper_arm_link'))}
    assert case.disabled - adjacent == expected


def test_adjacent_mesh_overlaps_stay_within_the_existing_joint_tolerance(case):
    """
    Sample raw contacts, independently of the allowed-collision matrix.

    These mesh seams persist throughout each joint's motion. This is a finite geometry
    regression within the checker's existing 10 mm overlap tolerance, not a physical proof.
    """
    objects = case.checker._link_objects
    for name, joint in case.checker._joints.items():
        pair = (joint['parent'], joint['child'])
        if joint['type'] == 'fixed' or any(link not in objects for link in pair):
            continue
        for angle in np.linspace(*joint['limit'], 81):
            contact, depth = case.raw_contact({name: float(angle)}, pair)
            if not (case.six_dof and name in ('wrist_yaw_joint', 'wrist_roll_joint')):
                assert contact, (pair, angle, 'expected a persistent joint mesh seam')
            assert depth <= case.checker._collision_margin, (pair, angle, depth)


def test_wrist_and_camera_pairs_never_touch_across_relative_joint_samples(so101_case):
    """These pairs sit close together but must never touch, or they would block planning."""
    case = so101_case  # the SO100 has no wrist or camera pairs
    pairs = [] if case.six_dof else [('moving_jaw_link', 'wrist_link')]
    if 'wrist_camera_mount_link' in case.links:
        pairs += [('moving_jaw_link', 'wrist_camera_mount_link')]
        if not case.six_dof:
            pairs += [('wrist_link', 'wrist_camera_mount_link')]
        else:
            pairs += [('wrist_yaw_link', 'wrist_camera_mount_link')]
    for pair in pairs:
        joints = sorted(
            n
            for n in case.checker.joints_between(*pair)
            if case.checker._joints[n]['type'] != 'fixed'
        )
        samples = [np.linspace(*case.limits(n), 21) for n in joints]
        for values in itertools.product(*samples):
            pose = dict(zip(joints, values))
            contact, depth = case.raw_contact(pose, pair)
            assert not contact, (pair, pose, depth)


def test_known_harmful_contacts_remain_enabled_and_collide(case):
    """Positive controls prevent an over-permissive SRDF from passing clearance-only tests."""
    if case.model == 'so101':
        poses = [
            (
                ('shoulder_link', 'lower_arm_link'),
                {
                    'shoulder_lift_joint': -1.5,
                    'elbow_flex_joint': case.limits('elbow_flex_joint')[0],
                },
            )
        ]
        if 'wrist_camera_mount_link' in case.links:
            camera_pose = (
                {
                    'shoulder_pan_joint': 1.59737,
                    'shoulder_lift_joint': -0.94173,
                    'elbow_flex_joint': -1.56355,
                    'wrist_flex_joint': 0.03664,
                    'wrist_yaw_joint': -0.3154,
                    'wrist_roll_joint': 1.72678,
                    'gripper_joint': -0.1936,
                }
                if case.six_dof
                else {
                    'shoulder_pan_joint': -1.02,
                    'shoulder_lift_joint': -0.94,
                    'elbow_flex_joint': -0.95,
                    'wrist_flex_joint': -0.13,
                    'wrist_roll_joint': -1.13,
                    'gripper_joint': -1.7,
                }
            )
            poses.append((('base_link', 'wrist_camera_mount_link'), camera_pose))
    else:
        poses = [
            (
                ('base_link', 'lower_arm_link'),
                {
                    'shoulder_pan_joint': -1.37,
                    'shoulder_lift_joint': 3.43,
                    'elbow_flex_joint': -0.82,
                    'wrist_flex_joint': -0.71,
                    'wrist_roll_joint': 1.5,
                    'gripper_joint': 0.13,
                },
            )
        ]
    for pair, pose in poses:
        assert frozenset(pair) not in case.disabled, (pair, 'harmful collision is disabled')
        for name, value in pose.items():
            lo, hi = case.limits(name)
            assert lo <= value <= hi, (name, value)
        assert case.raw_contact(pose, pair)[0], (pair, 'positive control lost contact')


def test_only_so101_has_a_rest_state_and_it_is_defined_once():
    """`rest` is a fixed named state in the SO101's extras file; the SO100 has none."""
    names = [s.get('name') for s in Case('so101', 'true').srdf_root.findall('group_state')]
    assert names.count('rest') == 1, 'rest is missing or defined more than once'
    assert 'rest' not in Case('so100', 'true').states


def test_so100_start_pose_overlap_is_disabled():
    """
    Keep the SO100 base and upper-arm zero-pose overlap excluded from planning checks.

    The SO100's base_link and upper_arm_link overlap at all zeros; if the SRDF ever enables
    that pair again, MoveIt refuses every plan from the start pose.
    """
    so100 = Case('so100', 'true')
    assert frozenset(('base_link', 'upper_arm_link')) in so100.disabled
    # Unlike the joint seams, this is a localized model overlap near shoulder_lift=0.
    # Guard the audited shallow exception without using the checker's own filtering.
    contacts = 0
    for pan in np.linspace(*so100.limits('shoulder_pan_joint'), 21):
        for lift in np.linspace(*so100.limits('shoulder_lift_joint'), 201):
            contact, depth = so100.raw_contact(
                {'shoulder_pan_joint': pan, 'shoulder_lift_joint': lift},
                ('base_link', 'upper_arm_link'),
            )
            if contact:
                contacts += 1
                assert abs(lift) < 0.02 and depth < 0.003, (pan, lift, depth)
    assert contacts > 0, 'the model no longer needs its reference-pose overlap exception'


@pytest.fixture(scope='module', params=['true', 'false'], ids=['camera_true', 'camera_false'])
def pgripper_case(request):
    return Case('so101', request.param, pgripper='true')


def test_pgripper_open_and_closed_states_are_the_ends_of_the_pinion_range(pgripper_case):
    """The stock claw values would drive the pinion to the wrong place, or past its limit."""
    lower, upper = pgripper_case.limits('gripper_joint')
    assert pgripper_case.states['open'] == {'gripper_joint': lower}
    assert pgripper_case.states['closed'] == {'gripper_joint': upper}


def test_pgripper_jaws_are_not_planning_joints_and_the_urdf_has_no_stock_claw(pgripper_case):
    """The jaws follow the pinion (mimic), so MoveIt plans only the pinion."""
    assert {'left_jaw_joint', 'right_jaw_joint'} <= set(pgripper_case.joints)
    assert 'moving_jaw_link' not in pgripper_case.links
    groups = pgripper_case.srdf_root.findall('group')
    gripper = next(g for g in groups if g.get('name') == 'gripper')
    assert [j.get('name') for j in gripper.findall('joint')] == ['gripper_joint']


def test_pgripper_open_and_closed_hold_no_enabled_contact_below_the_fingertip_touch(pgripper_case):
    """Closed is the upper limit, where the jaws must still clear each other."""
    for name in ('open', 'closed'):
        distance, a, b = pgripper_case.closest_enabled_pair(pgripper_case.states[name])
        assert distance > 0, f'{name}: {a} touches {b} (MoveIt would refuse planning)'


def test_pgripper_rejects_so100():
    with pytest.raises(ValueError, match='pgripper is supported only for so101'):
        Case('so100', 'true', pgripper='true')


def _stock_config(name):
    import yaml

    path = pathlib.Path(__file__).resolve().parents[1] / 'config' / name
    return yaml.safe_load(path.read_text(encoding='utf-8')), path.parent


def test_six_dof_overlay_matches_the_stock_wrist():
    """six_dof.yaml repeats parts of the stock files; keep it in step with them."""
    import yaml

    from so_arm_control.utilities import load_config

    config = pathlib.Path(__file__).resolve().parents[1] / 'config'
    overlay = yaml.safe_load((config / 'six_dof.yaml').read_text(encoding='utf-8'))
    assert all((config / name).exists() for name in overlay)
    stock, _ = _stock_config('joint_limits.yaml')
    merged = load_config(config / 'joint_limits.yaml', six_dof=True)['joint_limits']
    # Yaw is the roll joint's entry, and every arm joint has the 20 rad/s^2 commissioning cap.
    roll = stock['joint_limits']['wrist_roll_joint']
    assert merged['wrist_yaw_joint'] == {**roll, 'max_acceleration': 20.0}
    for name, limits in stock['joint_limits'].items():
        if name != 'gripper_joint':
            assert limits['max_acceleration'] >= 20.0, name
            assert merged[name]['max_acceleration'] == 20.0, name
    assert merged['gripper_joint'] == stock['joint_limits']['gripper_joint']
    # The arm joint list is the stock one with yaw before roll.
    controllers, _ = _stock_config('moveit_controllers.yaml')
    arm = controllers['moveit_simple_controller_manager']['arm_trajectory_controller']['joints']
    expected = [*arm[:-1], 'wrist_yaw_joint', arm[-1]]
    assert arm[-1] == 'wrist_roll_joint'
    merged_controllers = load_config(config / 'moveit_controllers.yaml', six_dof=True)
    manager = merged_controllers['moveit_simple_controller_manager']
    assert manager['arm_trajectory_controller']['joints'] == expected
    # Only pick_ik changes: position and orientation get equal weight.
    kdl = load_config(config / 'kinematics_kdl.yaml', six_dof=True)
    assert kdl == _stock_config('kinematics_kdl.yaml')[0]
    assert load_config(config / 'kinematics_pick_ik.yaml', six_dof=True)['manipulator'][
        'rotation_scale'
    ] == 1.0
