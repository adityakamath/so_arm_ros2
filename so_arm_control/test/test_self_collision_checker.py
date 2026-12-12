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

from ament_index_python.packages import get_package_share_directory
import pytest
from so_arm_control.utilities.self_collision_checker import SelfCollisionChecker


def _pair_in(pairs, a, b):
    return (a, b) in pairs or (b, a) in pairs


@pytest.fixture(scope='module')
def checker(so101_robot_description):
    return SelfCollisionChecker(so101_robot_description)


class TestConstruction:

    def test_checked_pairs_populated(self, checker):
        assert len(checker.checked_pairs) > 0

    def test_joints_between_cache_covers_every_checked_pair(self, checker):
        for a, b in checker.checked_pairs:
            assert (a, b) in checker.joints_between_cache

    def test_fixed_adjacent_pair_excluded(self, checker):
        """Exclude fixed-joint rigid assemblies from collision checks."""
        assert not _pair_in(checker.checked_pairs, 'gripper_link', 'wrist_camera_mount_link')

    def test_non_adjacent_pair_included(self, checker):
        """Base_link/upper_arm_link (2 real joints apart) are a genuine collision candidate."""
        assert _pair_in(checker.checked_pairs, 'base_link', 'upper_arm_link')


@pytest.fixture(scope='module')
def so100_checker():
    urdf = subprocess.run(
        [
            'xacro',
            get_package_share_directory('so_arm_description') + '/urdf/so100/so100.urdf.xacro',
        ],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    return SelfCollisionChecker(urdf)


class TestSo100:
    """
    Check collision geometry and joint limits specific to the SO100.

    The SO100 has its own geometry, joint limits and gripper range; everything above ran on the
    SO101 only.
    """

    def test_checked_pairs_populated(self, so100_checker):
        assert len(so100_checker.checked_pairs) > 0
        for a, b in so100_checker.checked_pairs:
            assert (a, b) in so100_checker.joints_between_cache

    def test_pair_overlapping_at_the_start_pose_is_not_checked(self, so100_checker):
        """
        Exclude the SO100 base and upper-arm overlap present at the zero pose.

        base_link and upper_arm_link already overlap with every joint at zero (a valid touch,
        not a collision), so they must not be tracked.
        """
        assert not _pair_in(so100_checker.checked_pairs, 'base_link', 'upper_arm_link')

    def test_non_adjacent_pair_included(self, so100_checker):
        assert _pair_in(so100_checker.checked_pairs, 'base_link', 'lower_arm_link')

    def test_start_pose_is_collision_free(self, so100_checker):
        assert so100_checker.check({}) == []

    # Found by sweeping random joint values within the SO100's limits: the only contact is the
    # named pair.
    @pytest.mark.parametrize(
        'pair, joints',
        [
            (
                ('gripper_link', 'shoulder_link'),
                {
                    'shoulder_pan_joint': 0.24,
                    'shoulder_lift_joint': 2.17,
                    'elbow_flex_joint': -0.19,
                    'wrist_flex_joint': -0.62,
                    'wrist_roll_joint': -0.43,
                    'gripper_joint': 1.38,
                },
            ),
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
            ),
            (
                ('moving_jaw_link', 'upper_arm_link'),
                {
                    'shoulder_pan_joint': -1.44,
                    'shoulder_lift_joint': 0.44,
                    'elbow_flex_joint': -0.8,
                    'wrist_flex_joint': 1.2,
                    'wrist_roll_joint': -2.8,
                    'gripper_joint': 1.58,
                },
            ),
        ],
    )
    def test_real_collision_is_detected(self, so100_checker, pair, joints):
        collisions = so100_checker.check(joints)
        assert len(collisions) == 1 and _pair_in(collisions, *pair), collisions


class TestMeshScale:
    """
    The camera mount STL is in millimetres and the URDF scales it by 0.001.

    The checker used to ignore <mesh scale>, which modelled the mount ~1000x too large and
    nowhere near the arm, so it never collided with anything.
    """

    def test_mount_is_modelled_at_its_real_size(self, checker):
        radius = checker._link_bounds['wrist_camera_mount_link'][1]
        assert radius < 0.1, f'camera mount bounding radius {radius} m - mesh scale ignored?'

    # Configurations found by sweeping random joint values within limits: the only contact is
    # the camera mount touching the named link. The old checker reported none of these.
    @pytest.mark.parametrize(
        'other, joints',
        [
            (
                'base_link',
                {
                    'shoulder_pan_joint': -1.02,
                    'shoulder_lift_joint': -0.94,
                    'elbow_flex_joint': -0.95,
                    'wrist_flex_joint': -0.13,
                    'wrist_roll_joint': -1.13,
                    'gripper_joint': -1.7,
                },
            ),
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
            (
                'upper_arm_link',
                {
                    'shoulder_pan_joint': -0.36,
                    'shoulder_lift_joint': 1.29,
                    'elbow_flex_joint': -0.88,
                    'wrist_flex_joint': -1.31,
                    'wrist_roll_joint': -1.67,
                    'gripper_joint': -0.57,
                },
            ),
        ],
    )
    def test_mount_collision_is_detected(self, checker, other, joints):
        collisions = checker.check(joints)
        assert len(collisions) == 1 and _pair_in(
            collisions, other, 'wrist_camera_mount_link'
        ), collisions

    def test_mount_clear_at_zero_pose(self, checker):
        assert checker.check({}) == []


class TestJointsBetween:

    def test_two_joint_separation(self, checker):
        assert checker.joints_between('base_link', 'upper_arm_link') == {
            'shoulder_pan_joint',
            'shoulder_lift_joint',
        }

    def test_longer_chain_separation(self, checker):
        assert checker.joints_between('lower_arm_link', 'moving_jaw_link') == {
            'wrist_flex_joint',
            'wrist_roll_joint',
            'gripper_joint',
        }

    def test_same_link_is_empty(self, checker):
        assert checker.joints_between('base_link', 'base_link') == set()


class TestCheck:

    def test_rest_pose_is_collision_free(self, checker):
        """The real robot must not start out self-colliding at its own zero pose."""
        assert checker.check({}) == []

    def test_shoulder_lift_back_with_the_elbow_at_its_lower_limit_collides(self, checker):
        """Check shoulder and lower-arm contact with the lift back and the elbow at -1.57."""
        colliding = checker.check({'shoulder_lift_joint': -1.5, 'elbow_flex_joint': -1.57})
        assert _pair_in(colliding, 'shoulder_link', 'lower_arm_link')

    def test_small_elbow_flex_deflection_stays_clear(self, checker):
        """Sanity control for the case above: a small, unremarkable elbow bend is not flagged."""
        assert checker.check({'elbow_flex_joint': -0.2}) == []

    def test_restricting_to_pairs_narrows_result(self, checker):
        """An explicit `pairs` list narrows evaluation, even if other pairs would collide."""
        colliding = checker.check(
            {'shoulder_lift_joint': -1.5, 'elbow_flex_joint': -1.57},
            pairs=[('base_link', 'upper_arm_link')],
        )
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
        closed = pgripper_checker._forward_kinematics({'gripper_joint': 2.17})
        travel = 2.17 * 0.0115
        left_shift = closed['left_jaw_link'][1] - open_pose['left_jaw_link'][1]
        right_shift = closed['right_jaw_link'][1] - open_pose['right_jaw_link'][1]
        # The jaws move toward each other, along the gripper's X axis.
        gripper_x = open_pose['gripper_link'][0][:, 0]
        assert left_shift @ gripper_x == pytest.approx(travel, abs=1e-6)
        assert right_shift @ gripper_x == pytest.approx(-travel, abs=1e-6)

    @pytest.mark.parametrize('pose', ('_REST', '_READY'))
    @pytest.mark.parametrize('angle', (0.0, 0.5, 1.1, 1.8, 2.17))
    def test_no_collision_at_any_gripper_angle_in_the_validated_range(
        self, pgripper_checker, pose, angle
    ):
        joints = {**getattr(self, pose), 'gripper_joint': angle}
        assert pgripper_checker.check(joints) == []

    def test_sliding_and_meshing_pairs_are_not_checked(self, pgripper_checker):
        # The jaws slide in the base and mesh with the pinion by design.
        for jaw in ('left_jaw_link', 'right_jaw_link'):
            assert not _pair_in(pgripper_checker.checked_pairs, 'gripper_link', jaw)
        assert not _pair_in(pgripper_checker.checked_pairs, 'gripper_link', 'gripper_pinion_link')
