"""The leader watchdog: when the follower is sent back to rest, and when it follows again."""

import re
from pathlib import Path

import yaml

from so_arm_bringup.leader_watchdog_node import LeaderWatchdog, rest_positions

TIMEOUT, RESUME = 1.0, 2.0


def _feed(watchdog, start, stop, rate=0.1):
    """Deliver messages every `rate` s over [start, stop); return the last tick's answer."""
    t, lost = start, watchdog.lost
    while t < stop:
        watchdog.on_message(t)
        lost = watchdog.tick(t)
        t = round(t + rate, 6)
    return lost


def test_nothing_is_lost_before_the_first_message():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    assert not any(watchdog.tick(t) for t in (0.0, 5.0, 60.0))


def test_a_steady_leader_is_never_lost():
    assert not _feed(LeaderWatchdog(TIMEOUT, RESUME), 0.0, 30.0)


def test_silence_longer_than_the_timeout_loses_the_leader():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 5.0)
    assert not watchdog.tick(5.0 + 0.9)  # a brief gap is tolerated
    assert watchdog.tick(5.0 + 1.2)
    assert watchdog.tick(5.0 + 30.0)  # and it stays lost while silent


def test_the_leader_is_followed_again_only_after_it_publishes_steadily():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 5.0)
    assert watchdog.tick(8.0)
    # Back, but not for long enough yet:
    assert _feed(watchdog, 10.0, 11.5)
    # Steady for the resume time:
    assert not _feed(watchdog, 11.5, 13.0)


def test_a_flapping_leader_does_not_resume_between_gaps():
    watchdog = LeaderWatchdog(TIMEOUT, RESUME)
    _feed(watchdog, 0.0, 2.0)
    assert watchdog.tick(4.0)  # lost
    for start in (10.0, 13.0, 16.0):  # 1 s bursts separated by gaps beyond the timeout
        assert _feed(watchdog, start, start + 1.0)
        assert watchdog.tick(start + 2.5)


def test_rest_is_the_urdf_config_start_pose_or_zero_where_there_is_none():
    config = {'shoulder_lift_initial_position': 1.72, 'elbow_flex_initial_position': -1.55}
    rest = rest_positions(config)
    assert rest['shoulder_lift_joint'] == 1.72
    assert rest['elbow_flex_joint'] == -1.55
    assert rest['shoulder_pan_joint'] == 0.0 and rest['wrist_roll_joint'] == 0.0
    assert 'gripper_joint' not in rest  # the gripper is left where the leader had it


def test_config_file_sets_exactly_the_declared_parameters():
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'config' / 'leader_watchdog.yaml').read_text(encoding='utf-8'))
    params = config['/**/leader_watchdog_node']['ros__parameters']
    node = (root / 'so_arm_bringup' / 'leader_watchdog_node.py').read_text(encoding='utf-8')
    assert set(params) == set(re.findall(r"declare_parameter\('(\w+)'", node))
    assert params['timeout'] > 0 and params['resume_after'] > 0 and params['rate'] > 0
    assert params['timeout'] > 1 / params['rate']  # the check must run more often than the timeout


def test_follower_launch_loads_the_config_file():
    root = Path(__file__).resolve().parents[1]
    launch = (root / 'launch' / 'follower.launch.py').read_text(encoding='utf-8')
    assert "'leader_watchdog.yaml'" in launch


def test_node_publishes_lost_only_while_the_leader_is_tracked_and_selected():
    node = Path(__file__).resolve().parents[1] / 'so_arm_bringup' / 'leader_watchdog_node.py'
    source = node.read_text(encoding='utf-8')
    # The silence check runs always; "lost" is only published for the tracked leader.
    assert 'tick(time.monotonic()) and self._tracking and self._selected' in source
