"""ROS node parameters, QoS profiles and shutdown shared by control and bringup."""

import rclpy
from rclpy.duration import Duration
from rclpy.executors import Executor, ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    LivelinessPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.service import Service
from rclpy.service_introspection import ServiceIntrospectionState

# Best-effort, keep-last-1: realtime command/state streams where a stale sample should just be
# dropped in favor of the next one, not queued or retried.
REALTIME_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# Reliable + transient-local so a late-joining subscriber gets the last-published
# robot_description instead of missing it entirely.
ROBOT_DESCRIPTION_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# Reliable + transient-local so a late-joining subscriber immediately learns a SetBool-backed
# service's current state from the topic, instead of having to wait for (or introspect) the
# next call. Used for every 'X_active' status topic published alongside a SetBool service.
LATCHED_BOOL_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# Transient-local + reliable so a late-joining subscriber replays the last service call. The
# same profile as the emergency_stop service of sts_hardware_interface, and the one every
# switch service (`moveit`, `use_leader`) publishes its events with, see enable_service_events.
STATE_SERVICE_QOS = QoSProfile(
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    liveliness=LivelinessPolicy.AUTOMATIC,
    liveliness_lease_duration=Duration(seconds=1),
)


def enable_service_events(service: Service, node: Node) -> None:
    """
    Publish the requests and responses of `service` on `<service>/_service_event`.

    The same as sts_hardware_interface does for `/emergency_stop`: a subscriber such as a
    Foxglove button sees every call and its result, and gets the last one when it connects late
    (STATE_SERVICE_QOS).
    """
    service.configure_introspection(
        node.get_clock(), STATE_SERVICE_QOS, ServiceIntrospectionState.CONTENTS
    )


def public_service_event(service: str) -> tuple[str, str]:
    """
    Return the remapping that makes `<service>/_service_event` a normal, visible topic.

    ROS hides a topic whose last name part starts with an underscore, so a client such as the
    Foxglove bridge only sees the introspection events with `include_hidden:=true`. Give this
    remapping to every node that publishes or reads the events of `service` (a relative name,
    so it follows the node's namespace): they then use `<service>/service_event`.
    """
    return (f'{service}/_service_event', f'{service}/service_event')


def require_parameter(node: Node, name: str, array: bool = False):
    """
    Return a required parameter, raising if it's empty or unset.

    array=True requires a non-empty STRING_ARRAY; otherwise a non-empty STRING.
    """
    param_type = Parameter.Type.STRING_ARRAY if array else Parameter.Type.STRING
    default = [] if array else ''
    value = node.get_parameter_or(name, Parameter(name, param_type, default)).value
    if array:
        value = list(value)
    if not value:
        raise RuntimeError(
            f"Required parameter '{name}' is empty or unset - pass it via a parameters "
            f'yaml or -p {name}:="..." on the command line.'
        )
    return value


def spin_and_shutdown(node: Node | list[Node], executor: Executor | None = None) -> None:
    """
    Spin `node` (or `executor`, if given) until interrupt/shutdown, then clean up.

    `node` may be a single Node or a list (e.g. several nodes sharing one MultiThreadedExecutor)
    - every node in it gets destroyed on the way out either way. Common main()-body boilerplate
    shared by every so_arm_control node entry point.
    """
    nodes = node if isinstance(node, list) else [node]
    try:
        if executor is not None:
            executor.spin()
        else:
            rclpy.spin(nodes[0])
    except KeyboardInterrupt:
        print('Received keyboard interrupt!')
    except ExternalShutdownException:
        print('Received external shutdown request!')
    except RuntimeError:
        # Jazzy's rclpy can fail inside take_message while SIGINT shuts the context down. That
        # is a shutdown race, not a fault; anything raised while the context is still ok is one.
        if rclpy.ok():
            raise
    finally:
        if executor is not None:
            executor.shutdown()
        for n in nodes:
            n.destroy_node()
        try:
            rclpy.try_shutdown()
        except RuntimeError:
            # Jazzy's rclpy can raise "rcl_shutdown already called" when the signal handler has
            # shut the context down at the same moment; it is shut down either way.
            pass
