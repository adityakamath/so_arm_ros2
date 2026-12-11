#!/usr/bin/env python3
"""
Test droop_calibration_node's input handling.

No stack and no hardware: the SRDF rest/ready lookup, pose validation and the refusal to fit mock
hardware.
"""

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import pytest
from rclpy.parameter import Parameter
from so_arm_control.droop_calibration_node import CalibrationError, DroopCalibration


@pytest.fixture
def node():
    n = DroopCalibration()
    yield n
    n.destroy_node()


def _set(node, **values):
    node.set_parameters([Parameter(k, value=v) for k, v in values.items()])


def _moveit_installed():
    try:
        get_package_share_directory('so_arm_moveit')
        return True
    except PackageNotFoundError:
        return False


# ---- poses ------------------------------------------------------------------------------------

@pytest.mark.skipif(not _moveit_installed(), reason='so_arm_moveit is not installed')
def test_rest_and_ready_come_from_the_srdf_states_by_default(node):
    rest, ready = node.poses()
    assert rest.tolist() == [0.0, 1.72, -1.55, -0.99, 0.0]
    assert ready.tolist() == [0.0, 0.5, 0.5, 0.5, 0.0]


@pytest.mark.skipif(not _moveit_installed(), reason='so_arm_moveit is not installed')
def test_so100_has_no_rest_state_so_it_must_be_given_explicitly(node):
    _set(node, model='so100')
    with pytest.raises(CalibrationError, match='rest'):
        node.poses()
    _set(node, rest='0,1.5,-1.5,-1,0', ready='0,0.5,0.5,0.5,0')
    rest, ready = node.poses()
    assert rest.tolist() == [0.0, 1.5, -1.5, -1.0, 0.0]


def test_explicit_poses_override_the_srdf(node):
    _set(node, rest='0,1.0,-1.0,-0.5,0', ready='0,0.2,0.2,0.2,0')
    rest, ready = node.poses()
    assert rest.tolist() == [0.0, 1.0, -1.0, -0.5, 0.0]
    assert ready.tolist() == [0.0, 0.2, 0.2, 0.2, 0.0]


def test_poses_with_the_wrong_number_of_values_are_rejected(node):
    _set(node, rest='0,1.0,-1.0', ready='0,0.2,0.2,0.2,0')
    with pytest.raises(CalibrationError, match='5 values'):
        node.poses()


@pytest.mark.parametrize('rest, ready', [
    ('0.3,1.0,-1.0,-0.5,0', '0,0.2,0.2,0.2,0'),   # shoulder_pan differs
    ('0,1.0,-1.0,-0.5,0.3', '0,0.2,0.2,0.2,0'),   # wrist_roll differs
])
def test_the_pan_and_roll_joints_must_not_move_between_rest_and_ready(node, rest, ready):
    _set(node, rest=rest, ready=ready)
    with pytest.raises(CalibrationError, match='must stay put'):
        node.poses()


def test_identical_rest_and_ready_are_rejected(node):
    _set(node, rest='0,1.0,-1.0,-0.5,0', ready='0,1.0,-1.0,-0.5,0')
    with pytest.raises(CalibrationError, match='same pose'):
        node.poses()


# ---- refusals before anything moves -----------------------------------------------------------

def test_fitting_mock_hardware_is_refused_before_the_stack_is_even_contacted(node, tmp_path):
    _set(node, use_mock='true', apply=True, output_dir=str(tmp_path))
    with pytest.raises(CalibrationError, match='mock hardware'):
        node.run()


@pytest.mark.parametrize('fractions', ['0.5,0.25,1.0', '0.25,0.5', 'a,b', ''])
def test_unusable_fractions_are_reported_as_a_calibration_error(node, tmp_path, fractions):
    _set(node, fractions=fractions, output_dir=str(tmp_path))
    with pytest.raises(CalibrationError, match='fractions'):
        node.run()


@pytest.mark.parametrize('values', [{'rounds': 0}, {'verify_rounds': 0}])
def test_zero_rounds_are_rejected(node, tmp_path, values):
    _set(node, output_dir=str(tmp_path), **values)
    with pytest.raises(CalibrationError, match='at least 1'):
        node.run()
