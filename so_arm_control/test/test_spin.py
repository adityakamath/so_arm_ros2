"""spin_and_shutdown: nodes are destroyed and a context that is already shut down is not an error."""
from types import SimpleNamespace

import rclpy
from so_arm_control.so_arm_utils.spin import spin_and_shutdown


def _node(destroyed):
    return SimpleNamespace(destroy_node=lambda: destroyed.append(True))


def test_nodes_are_destroyed_after_an_interrupt(monkeypatch):
    destroyed = []

    def interrupted(node):
        raise KeyboardInterrupt

    monkeypatch.setattr(rclpy, 'spin', interrupted)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)
    spin_and_shutdown(_node(destroyed))
    assert destroyed == [True]


def test_a_context_shut_down_by_the_signal_handler_is_not_an_error(monkeypatch):
    def already_shut_down():
        raise RuntimeError('failed to shutdown: rcl_shutdown already called on the given context')

    monkeypatch.setattr(rclpy, 'spin', lambda node: None)
    monkeypatch.setattr(rclpy, 'try_shutdown', already_shut_down)
    spin_and_shutdown(_node([]))
