"""When the follower may switch between MoveIt and tracking: the tracking manager's rules."""

from so_arm_bringup.tracking_manager_node import TrackingState


def test_starting_with_moveit_idle_is_allowed():
    allowed, _, nothing = TrackingState().check(True)
    assert allowed and not nothing


def test_starting_twice_is_a_no_op():
    allowed, _, nothing = TrackingState(tracking=True).check(True)
    assert allowed and nothing


def test_estop_blocks_tracking():
    allowed, message, _ = TrackingState(estop=True).check(True)
    assert not allowed and 'e-stop' in message


def test_moveit_execution_blocks_tracking():
    allowed, message, _ = TrackingState(moveit_busy=True).check(True)
    assert not allowed and 'MoveIt' in message


def test_stopping_is_always_allowed_even_during_estop():
    allowed, _, nothing = TrackingState(tracking=True, estop=True).check(False)
    assert allowed and not nothing


def test_stopping_when_not_tracking_is_a_no_op():
    allowed, _, nothing = TrackingState().check(False)
    assert allowed and nothing
