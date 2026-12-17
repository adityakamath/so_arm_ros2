"""Skill server helpers: approach poses, validation, result mapping."""

from pathlib import Path
import re

import pytest
from so_arm_bringup import skills


def test_zero_approach_is_straight_down_and_others_are_normalised():
    assert skills.unit((0, 0, 0)) == (0.0, 0.0, -1.0)
    assert skills.unit((0, 0, -5)) == (0.0, 0.0, -1.0)
    x, y, z = skills.unit((1, 0, -1))
    assert x == pytest.approx(0.7071, abs=1e-3) and z == pytest.approx(-0.7071, abs=1e-3)
    with pytest.raises(skills.SkillError):
        skills.unit((float('nan'), 0, 0))


def test_pre_grasp_is_above_a_top_down_grasp_and_retreat_goes_the_same_way():
    pre = skills.pre_pose_position((0.2, 0.0, 0.05), (0, 0, -1), 0.08)
    assert pre == pytest.approx((0.2, 0.0, 0.13))
    assert skills.retreat_position((0.2, 0.0, 0.05), (0, 0, -1), 0.08) == pytest.approx(pre)


def test_pre_grasp_for_a_side_approach_backs_off_against_the_direction():
    pre = skills.pre_pose_position((0.2, 0.0, 0.05), (1, 0, 0), 0.1)
    assert pre == pytest.approx((0.1, 0.0, 0.05))


def test_validate_pose_normalises_and_refuses_bad_poses():
    q = skills.validate_pose((0, 0, 0.1), (0, 0, 0, 2), min_z=0.0)
    assert q == (0, 0, 0, 1)
    for bad in (
        ((0, 0, 0.1), (0, 0, 0, 0)),
        ((float('inf'), 0, 0.1), (0, 0, 0, 1)),
        ((0, 0, -0.5), (0, 0, 0, 1)),
    ):
        with pytest.raises(skills.SkillError) as error:
            skills.validate_pose(*bad, min_z=0.0)
        assert error.value.code == skills.INVALID_REQUEST


def test_distance_zero_means_default_and_negative_is_invalid():
    assert skills.distance_or_default(0.0, 0.08) == 0.08
    assert skills.distance_or_default(0.05, 0.08) == 0.05
    for bad in (-0.1, float('nan')):
        with pytest.raises(skills.SkillError):
            skills.distance_or_default(bad, 0.08)


def test_incomplete_straight_line_is_refused():
    skills.check_path_fraction(0.99, 0.95)
    with pytest.raises(skills.SkillError) as error:
        skills.check_path_fraction(0.5, 0.95)
    assert error.value.code == skills.PLANNING_FAILED


def test_grasp_is_held_only_when_the_jaw_stopped_short_of_closed():
    assert skills.jaw_holds_something(-0.2, 0.225, 0.1)
    assert not skills.jaw_holds_something(0.2, 0.225, 0.1)


def test_moveit_errors_map_to_skill_codes():
    assert skills.map_moveit_error(1) == skills.OK
    assert skills.map_moveit_error(-12) == skills.COLLISION
    assert skills.map_moveit_error(-31) == skills.UNREACHABLE
    assert skills.map_moveit_error(-5) == skills.EXECUTION_FAILED
    assert skills.map_moveit_error(-8) == skills.CANCELED
    assert skills.map_moveit_error(-2) == skills.PLANNING_FAILED


def test_gripper_commands_are_limited_to_the_joint_range():
    assert skills.gripper_target('open', 0, -0.86, 0.225, -1.95, 0.225) == -0.86
    assert skills.gripper_target('close', 0, -0.86, 0.225, -1.95, 0.225) == 0.225
    assert skills.gripper_target('position', -1.0, -0.86, 0.225, -1.95, 0.225) == -1.0
    for command, position in (('position', 1.0), ('wave', 0.0)):
        with pytest.raises(skills.SkillError):
            skills.gripper_target(command, position, -0.86, 0.225, -1.95, 0.225)


def test_result_codes_match_the_interface_definition():
    msg = Path(__file__).resolve().parents[2] / 'so_arm_interfaces' / 'msg' / 'ResultCode.msg'
    codes = {n: int(v) for n, v in re.findall(r'uint8 (\w+) = (\d+)', msg.read_text())}
    assert codes == {name: getattr(skills, name) for name in codes}


def test_skills_config_sets_exactly_the_declared_parameters():
    root = Path(__file__).resolve().parents[1]
    import yaml

    params = yaml.safe_load((root / 'config' / 'skills.yaml').read_text())['/**/skill_server_node'][
        'ros__parameters'
    ]
    node = (root / 'so_arm_bringup' / 'skill_server_node.py').read_text()
    block = node.split('for name, default in (')[1].split('):\n            self.declare_parameter')[0]
    assert set(params) == set(re.findall(r"^\s+\('(\w+)',", block, re.MULTILINE))
