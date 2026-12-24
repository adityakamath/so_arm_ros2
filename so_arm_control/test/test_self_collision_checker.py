#!/usr/bin/env python3
"""
Pure-logic unit tests for self_collision_checker.SelfCollisionChecker.

Built against the real so101 robot_description (package:// mesh URIs, real STL meshes
on disk).

The elbow_flex_joint self-collision case below is a REAL collision on the real robot at its
own joint limit (shoulder_link intersects lower_arm_link near elbow_flex_joint's lower bound)
- found by sweeping every checked joint's own range in isolation before writing this test, not
constructed synthetically. An unclamped path through this pose is a real self-collision.
"""

import subprocess
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
from so_arm_control.utilities.collision_resolution import CollisionResolver
from so_arm_control.utilities.self_collision_checker import SelfCollisionChecker


def _pair_in(pairs, a, b):
    return (a, b) in pairs or (b, a) in pairs


@pytest.fixture(scope='module')
def checker(so101_robot_description):
    return SelfCollisionChecker(so101_robot_description)


class TestConstruction:

    def test_checked_pairs_are_the_real_collision_candidates(self, checker):
        assert len(checker.checked_pairs) > 0
        for a, b in checker.checked_pairs:
            assert (a, b) in checker.joints_between_cache
        # Fixed-joint rigid assemblies are excluded from collision checks.
        assert not _pair_in(checker.checked_pairs, 'gripper_link', 'wrist_camera_mount_link')
        # Base_link/upper_arm_link (2 real joints apart) are a genuine collision candidate.
        assert _pair_in(checker.checked_pairs, 'base_link', 'upper_arm_link')


class TestMeshScale:
    """
    The camera mount STL is in millimetres and the URDF scales it by 0.001.

    The checker used to ignore <mesh scale>, which modelled the mount ~1000x too large and
    nowhere near the arm, so it never collided with anything.
    """

    def test_mount_is_modelled_at_its_real_size_and_clear_at_zero_pose(self, checker):
        radius = checker._link_bounds['wrist_camera_mount_link'][1]
        assert radius < 0.1, f'camera mount bounding radius {radius} m - mesh scale ignored?'
        assert checker.check({}) == []  # the real robot must not start out self-colliding

    # Configurations found by sweeping random joint values within limits: the only contact is
    # the camera mount touching the named link. The old checker reported none of these.
    @pytest.mark.parametrize(
        'other, joints',
        [
            (
                'shoulder_link',
                {
                    'shoulder_pan_joint': 0.89,
                    'shoulder_lift_joint': 0.29,
                    'elbow_flex_joint': -1.22,
                    'wrist_flex_joint': -0.87,
                    'wrist_roll_joint': -0.92,
                    'gripper_joint': 0.1,
                },
            ),
        ],
    )
    def test_mount_collision_is_detected(self, checker, other, joints):
        collisions = checker.check(joints)
        assert len(collisions) == 1 and _pair_in(
            collisions, other, 'wrist_camera_mount_link'
        ), collisions


class TestJointsBetween:

    def test_joints_between_two_links(self, checker):
        assert checker.joints_between('base_link', 'upper_arm_link') == {
            'shoulder_pan_joint',
            'shoulder_lift_joint',
        }
        assert checker.joints_between('lower_arm_link', 'moving_jaw_link') == {
            'wrist_flex_joint',
            'wrist_roll_joint',
            'gripper_joint',
        }
        assert checker.joints_between('base_link', 'base_link') == set()


class TestCheck:

    def test_collision_is_found_cleared_and_restricted_to_pairs(self, checker):
        """Check shoulder and lower-arm contact with the lift back and the elbow at -1.57."""
        pose = {'shoulder_lift_joint': -1.5, 'elbow_flex_joint': -1.57}
        assert _pair_in(checker.check(pose), 'shoulder_link', 'lower_arm_link')
        # Sanity control: a small, unremarkable elbow bend is not flagged.
        assert checker.check({'elbow_flex_joint': -0.2}) == []
        # An explicit `pairs` list narrows evaluation, even if other pairs would collide.
        colliding = checker.check(pose, pairs=[('base_link', 'upper_arm_link')])
        assert all(_pair_in([p], 'base_link', 'upper_arm_link') for p in colliding)


class TestSyntheticPositiveControl:
    """Minimal two-link URDF, one real mesh at a small offset - exercises FCL directly."""

    @pytest.fixture(scope='class')
    @classmethod
    def synthetic_checker(cls):
        mesh_uri = 'package://so_arm_description/meshes/so101/base_so101_v2.stl'
        urdf = f"""<?xml version="1.0"?>
<robot name="synthetic_collision">
  <link name="link_a">
    <collision><geometry><mesh filename="{mesh_uri}"/></geometry></collision>
  </link>
  <link name="link_b">
    <collision><geometry><mesh filename="{mesh_uri}"/></geometry></collision>
  </link>
  <joint name="joint_ab" type="fixed">
    <parent link="link_a"/>
    <child link="link_b"/>
    <origin xyz="0.01 0 0"/>
  </joint>
</robot>
"""
        # collision_margin=0 - link_a/link_b are directly parent/child, so _collide() would
        # otherwise require a deeper penetration than this 1cm-offset overlap actually produces
        # (real mesh-mesh penetration_depth is a local single-contact metric, not a volume - it
        # comes out far smaller than the 1cm offset itself).
        return SelfCollisionChecker(urdf, collision_margin=0.0, intersection_margin=0.0)

    def test_zero_offset_duplicate_mesh_collides(self, synthetic_checker):
        # link_a/link_b are the identical mesh (roughly 0.11 x 0.07 x 0.09 m), offset by only
        # 1cm - deep, deliberate overlap, well clear of FCL's degenerate exactly-coincident-
        # surface case. checked_pairs construction is bypassed to test _collide() directly.
        result = synthetic_checker._collide({}, [('link_a', 'link_b')])
        assert result == [('link_a', 'link_b')]


class TestPrismaticAndMimicJoints:
    """A prismatic joint slides along its axis and a mimic joint follows the joint it mimics."""

    @pytest.fixture(scope='class')
    @classmethod
    def slider_checker(cls):
        mesh = 'package://so_arm_description/meshes/so101/base_so101_v2.stl'
        links = ''.join(
            f'<link name="{name}"><collision><geometry><mesh filename="{mesh}"/></geometry>'
            '</collision></link>'
            for name in ('link_a', 'link_b', 'link_c')
        )
        urdf = f"""<?xml version="1.0"?>
<robot name="sliders">
  {links}
  <joint name="slider" type="prismatic">
    <parent link="link_a"/><child link="link_b"/>
    <origin xyz="0 0 0.1"/><axis xyz="1 0 0"/><limit lower="0" upper="0.05"/>
  </joint>
  <joint name="follower" type="prismatic">
    <parent link="link_a"/><child link="link_c"/>
    <origin xyz="0 0 0"/><axis xyz="0 1 0"/><limit lower="0" upper="0.1"/>
    <mimic joint="slider" multiplier="2.0" offset="0.001"/>
  </joint>
</robot>
"""
        return SelfCollisionChecker(urdf)

    def test_prismatic_joint_slides_along_its_axis(self, slider_checker):
        _, t = slider_checker._forward_kinematics({'slider': 0.03})['link_b']
        assert t == pytest.approx([0.03, 0.0, 0.1])

    def test_mimic_joint_follows_its_source(self, slider_checker):
        _, t = slider_checker._forward_kinematics({'slider': 0.03})['link_c']
        assert t == pytest.approx([0.0, 0.061, 0.0])

    def test_a_joint_named_explicitly_overrides_its_mimic(self, slider_checker):
        _, t = slider_checker._forward_kinematics({'slider': 0.03, 'follower': 0.5})['link_c']
        assert t == pytest.approx([0.0, 0.5, 0.0])


@pytest.fixture(scope='module')
def pgripper_checker():
    urdf = subprocess.run(
        [
            'xacro',
            get_package_share_directory('so_arm_description') + '/urdf/so101/so101.urdf.xacro',
            'pgripper:=true',
        ],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    return SelfCollisionChecker(urdf)


class TestParallelGripper:

    _REST = {'shoulder_lift_joint': 1.72, 'elbow_flex_joint': -1.55, 'wrist_flex_joint': -0.99}
    _READY = {'shoulder_lift_joint': 0.5, 'elbow_flex_joint': 0.5, 'wrist_flex_joint': 0.5}

    def test_jaws_close_with_the_pinion(self, pgripper_checker):
        open_pose = pgripper_checker._forward_kinematics({'gripper_joint': 0.0})
        upper = pgripper_checker._joints['gripper_joint']['limit'][1]
        closed = pgripper_checker._forward_kinematics({'gripper_joint': upper})
        travel = upper * 0.0115
        left_shift = closed['left_jaw_link'][1] - open_pose['left_jaw_link'][1]
        right_shift = closed['right_jaw_link'][1] - open_pose['right_jaw_link'][1]
        # The jaws move toward each other, along the gripper's X axis.
        gripper_x = open_pose['gripper_link'][0][:, 0]
        assert left_shift @ gripper_x == pytest.approx(travel, abs=1e-6)
        assert right_shift @ gripper_x == pytest.approx(-travel, abs=1e-6)

    @pytest.mark.parametrize('pose', ('_REST', '_READY'))
    @pytest.mark.parametrize('fraction', (0.0, 0.5, 1.0))
    def test_no_collision_at_any_gripper_angle_in_the_validated_range(
        self, pgripper_checker, pose, fraction
    ):
        lower, upper = pgripper_checker._joints['gripper_joint']['limit']
        angle = lower + fraction * (upper - lower)
        joints = {**getattr(self, pose), 'gripper_joint': angle}
        assert pgripper_checker.check(joints) == []

    def test_sliding_and_meshing_pairs_are_not_checked(self, pgripper_checker):
        # The jaws slide in the base and mesh with the pinion by design.
        for jaw in ('left_jaw_link', 'right_jaw_link'):
            assert not _pair_in(pgripper_checker.checked_pairs, 'gripper_link', jaw)
        assert not _pair_in(pgripper_checker.checked_pairs, 'gripper_link', 'gripper_pinion_link')


# ── every URDF variant: the checker must give the resolver only joints it can command ──────────

_VARIANTS = {
    'so101': ('so101', []),
    'so101_no_camera': ('so101', ['wrist_camera_urdf:=false']),
    'so101_6dof': ('so101', ['6dof:=true']),
    'pgripper': ('so101', ['pgripper:=true']),
    'pgripper_6dof': ('so101', ['pgripper:=true', '6dof:=true']),
    'pgripper_custom_range': (
        'so101', ['pgripper:=true', 'pgripper_lower:=0.2', 'pgripper_upper:=1.5']
    ),
    'so100': ('so100', []),
}


def _xacro(model, args):
    return subprocess.run(
        [
            'xacro',
            f"{get_package_share_directory('so_arm_description')}/urdf/{model}/{model}.urdf.xacro",
            *args,
        ],
        capture_output=True,
        text=True,
        check=True,
    ).stdout


@pytest.fixture(scope='module', params=list(_VARIANTS))
def variant_checker(request):
    model, args = _VARIANTS[request.param]
    return SelfCollisionChecker(_xacro(model, args))


class TestEveryVariant:

    def test_it_builds_and_the_robot_does_not_start_in_collision(self, variant_checker):
        assert variant_checker.checked_pairs
        assert variant_checker.check({}) == []
        assert variant_checker.unsupported_collision_links == []

    def test_only_commandable_joints_decide_a_collision(self, variant_checker):
        # A mimic joint (a gripper's jaw) is neither commanded nor measured: the resolver can
        # only move the joint that drives it, so joints_between must name that one.
        mimics = variant_checker.mimic_joints
        for pair, joints in variant_checker.joints_between_cache.items():
            assert joints, pair
            assert not (joints & mimics), (pair, joints & mimics)

    def test_mimic_joint_driver_is_commandable(self, variant_checker):
        # The bridge drops mimic joints from what it checks; the checker alone follows an
        # explicit value, as before.
        for name in variant_checker.mimic_joints:
            assert variant_checker._driver_joint(name) not in variant_checker.mimic_joints


def test_a_jaw_collision_is_resolved_by_clamping_not_rejected():
    """The pinion gripper's jaws are mimic joints: a collision of a jaw must still clamp."""
    checker = SelfCollisionChecker(_xacro('so101', ['pgripper:=true']))
    arm = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint', 'wrist_flex_joint',
           'wrist_roll_joint']
    names = [*arm, 'gripper_joint']
    rng = np.random.default_rng(3)
    target = None
    for _ in range(4000):
        pose = {n: float(rng.uniform(*checker._joints[n]['limit'])) for n in arm}
        found = checker.check({**pose, 'gripper_joint': 0.0})
        if found and all(any('jaw' in link for link in pair) for pair in found):
            target = pose
            break
    assert target is not None, 'no pose where only a jaw collides'
    current = {'shoulder_pan_joint': 0.0, 'shoulder_lift_joint': 1.72, 'elbow_flex_joint': -1.55,
               'wrist_flex_joint': -0.99, 'wrist_roll_joint': 0.0, 'gripper_joint': 0.0}
    values = {**target, 'gripper_joint': 0.0}
    assert CollisionResolver(checker, names).resolve(values, current)
    assert checker.check(values) == []


def test_a_slanted_joint_axis_is_normalised():
    urdf = """<robot name="r"><link name="a"/><link name="b"/>
      <joint name="j" type="revolute"><parent link="a"/><child link="b"/>
      <axis xyz="0 2 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    checker = SelfCollisionChecker.__new__(SelfCollisionChecker)
    SelfCollisionChecker._parse_joints(checker, ElementTree.fromstring(urdf))
    assert checker._joints['j']['axis'] == pytest.approx((0.0, 1.0, 0.0))
