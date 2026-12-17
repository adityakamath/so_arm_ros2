#!/usr/bin/env python3
"""
Record arm state and TF to MCAP and replay joint states as commands.

Record /joint_states + /state_interfaces_broadcaster/{names,values} + /tf to mcap, replay the
latest as commands.
"""

from datetime import datetime
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from control_msgs.msg import Float64Values, Keys
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import JointState
from so_arm_control.utilities import joint_positions
from so_arm_control.utilities.ros import (
    LATCHED_BOOL_QOS,
    REALTIME_QOS,
    require_parameter,
    spin_and_shutdown,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


class BagRecorder:
    """Opens/writes/closes an mcap bag under a timestamped subdirectory of recordings_dir."""

    def __init__(self, recordings_dir: str, topics: list[tuple[int, str, str]]):
        """`topics` is [(id, name, type), ...], passed straight to rosbag2_py.TopicMetadata."""
        self._recordings_dir = recordings_dir
        self._topics = topics
        self._writer = None
        self.bag_dir: str | None = None

    @property
    def is_recording(self) -> bool:
        return self._writer is not None

    def start(self) -> tuple[bool, str]:
        try:
            os.makedirs(self._recordings_dir, exist_ok=True)
        except OSError as exc:
            return False, f"Failed to create recordings_dir '{self._recordings_dir}': {exc}"
        stamp = datetime.now().strftime('%Y_%m_%d_%H_%M_%S')
        bag_dir = os.path.join(self._recordings_dir, stamp)

        writer = rosbag2_py.SequentialWriter()
        try:
            writer.open(
                rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'),
            )
        except RuntimeError as exc:
            return False, f"Failed to open bag at '{bag_dir}': {exc}"

        for topic_id, name, msg_type in self._topics:
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=topic_id,
                    name=name,
                    type=msg_type,
                    serialization_format='cdr',
                )
            )

        self._writer = writer
        self.bag_dir = bag_dir
        return True, f"Recording to '{bag_dir}'"

    def write(self, topic: str, raw: bytes, timestamp: int) -> None:
        if self._writer is None:
            return
        self._writer.write(topic, raw, timestamp)

    def stop(self) -> str | None:
        """Close the writer if open; return the bag_dir that was being recorded, or None."""
        if self._writer is None:
            return None
        self._writer.close()
        bag_dir = self.bag_dir
        self._writer = None
        self.bag_dir = None
        return bag_dir


class BagPlayer:
    """Owns loaded playback samples plus the looping/pause/resume timing state machine."""

    def __init__(self, replay_loops: int):
        # 0 = loop forever (until paused or e-stopped), N>0 = exactly N total passes.
        if replay_loops < 0:
            raise ValueError(f'replay_loops must be >= 0 (0 = loop forever), got {replay_loops}')
        self.replay_loops = replay_loops

        self.messages: list[tuple[float, JointState]] | None = None
        self.bag_dir: str | None = None
        self.index = 0
        self.elapsed_at_pause = 0.0  # seconds of playback consumed before the current segment
        # 'now' ref for the running segment; None = paused/stopped.
        self.segment_start: float | None = None
        self.completed = True
        self.loops_completed = 0

    @property
    def is_running(self) -> bool:
        return self.messages is not None and self.segment_start is not None

    def load_latest(self, recordings_dir: str, joint_states_topic: str) -> tuple[bool, str]:
        """Load the lexicographically-latest recording's joint_states samples."""
        if not os.path.isdir(recordings_dir):
            return False, 'No recordings found'
        candidates = sorted(
            name
            for name in os.listdir(recordings_dir)
            if os.path.isfile(os.path.join(recordings_dir, name, 'metadata.yaml'))
        )
        if not candidates:
            return False, 'No recordings found'
        bag_dir = os.path.join(recordings_dir, candidates[-1])

        reader = rosbag2_py.SequentialReader()
        try:
            reader.open(
                rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'),
            )
        except RuntimeError as exc:
            return False, f"Failed to open '{bag_dir}': {exc}"
        reader.set_filter(rosbag2_py.StorageFilter(topics=[joint_states_topic]))

        raw_messages = []
        while reader.has_next():
            _, data, t = reader.read_next()
            raw_messages.append((t, deserialize_message(data, JointState)))
        reader.close()

        if not raw_messages:
            return False, f"Recording '{bag_dir}' has no {joint_states_topic} samples"

        t0 = raw_messages[0][0]
        self.messages = [((t - t0) / 1e9, msg) for t, msg in raw_messages]
        self.bag_dir = bag_dir
        return True, f"Replaying '{bag_dir}' ({len(self.messages)} samples)"

    def arm(self) -> None:
        """Reset playback position for a freshly (re)loaded recording."""
        self.index = 0
        self.elapsed_at_pause = 0.0
        self.completed = False
        self.loops_completed = 0

    def start(self, now: float) -> None:
        self.segment_start = now

    def pause(self, now: float) -> None:
        self.elapsed_at_pause += now - self.segment_start
        self.segment_start = None

    def abort(self) -> None:
        self.segment_start = None
        self.completed = True

    def finish(self) -> None:
        self.segment_start = None
        self.completed = True

    def advance(self, now: float) -> tuple[JointState, bool, bool] | None:
        """
        Advance playback to `now`.

        Returns (sample, looped, finished) - `looped` true on the
        wrap-to-start tick, `finished` true once replay_loops is reached - or None if idle.
        """
        if not self.is_running:
            return None

        offset = self.elapsed_at_pause + (now - self.segment_start)
        last_offset = self.messages[-1][0]
        while self.index + 1 < len(self.messages) and self.messages[self.index + 1][0] <= offset:
            self.index += 1

        sample = self.messages[self.index][1]
        looped = False
        finished = False
        if offset >= last_offset and self.index == len(self.messages) - 1:
            self.loops_completed += 1
            if self.replay_loops == 0 or self.loops_completed < self.replay_loops:
                # Loop back to the start - joint_state_switch_node's velocity-limited ramp
                # smooths the jump from this last sample to the recording's first sample.
                self.index = 0
                self.elapsed_at_pause = 0.0
                self.segment_start = now
                looped = True
            else:
                self.finish()
                finished = True
        return sample, looped, finished


def _resolve_package_uri(value: str) -> str:
    """
    Resolve package and source URIs to filesystem paths.

    Resolve 'package://<pkg>/<subpath>' to that package's install-space share dir, or
    'src://<repo>/<subpath>' to the workspace's source tree; anything else is unchanged.
    """
    if value.startswith('package://'):
        pkg, _, subpath = value.removeprefix('package://').partition('/')
        return os.path.join(get_package_share_directory(pkg), subpath)
    if value.startswith('src://'):
        ws_root = os.path.dirname(os.path.dirname(get_package_prefix('so_arm_bringup')))
        return os.path.join(ws_root, 'src', value.removeprefix('src://'))
    return value


class RecordReplayNode(Node):
    """Owns 'record' and 'replay' (both SetBool); writes/reads mcap bags of 'joint_states'."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('record_replay_node', parameter_overrides=parameter_overrides)

        self._declare_parameters()

        self._recordings_dir = _resolve_package_uri(self.get_parameter('recordings_dir').value)
        self._joint_states_topic = self.get_parameter('joint_states_topic').value
        state_interfaces_topic = self.get_parameter('state_interfaces_topic').value
        self._state_names_topic = f'{state_interfaces_topic}/names'
        self._state_values_topic = f'{state_interfaces_topic}/values'
        self._state_names_raw: bytes | None = (
            None  # latched keys, re-written at the start of each bag
        )
        self._tf_topic = self.get_parameter('tf_topic').value
        estop_status_topic = self.get_parameter('estop_status_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._joint_names = require_parameter(self, 'joint_names', array=True)
        publish_rate = float(self.get_parameter('publish_rate').value)
        replay_loops = int(self.get_parameter('replay_loops').value)
        try:
            self._playback = BagPlayer(replay_loops)
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc

        self._recorder = BagRecorder(
            self._recordings_dir,
            [
                (0, self._joint_states_topic, 'sensor_msgs/msg/JointState'),
                (1, self._state_names_topic, 'control_msgs/msg/Keys'),
                (2, self._state_values_topic, 'control_msgs/msg/Float64Values'),
                (3, self._tf_topic, 'tf2_msgs/msg/TFMessage'),
            ],
        )

        self._estop_active = False

        # raw=True: forward the exact CDR bytes straight into the bag, no deserialize/reserialize
        # round-trip - also means this node never needs to know the message layout, only the type.
        self.create_subscription(
            JointState,
            self._joint_states_topic,
            self._on_joint_states_raw,
            10,
            raw=True,
        )
        # names is latched and published once, so it is cached and written when a recording starts
        self.create_subscription(
            Keys,
            self._state_names_topic,
            self._on_state_names_raw,
            LATCHED_BOOL_QOS,
            raw=True,
        )
        self.create_subscription(
            Float64Values,
            self._state_values_topic,
            self._on_state_values_raw,
            REALTIME_QOS,
            raw=True,
        )
        self.create_subscription(
            TFMessage,
            self._tf_topic,
            self._on_tf_raw,
            10,
            raw=True,
        )

        self._pub = self.create_publisher(JointState, output_topic, 10)
        self._self_client = self.create_client(SetBool, 'replay')

        record_active_topic = self.get_parameter('record_active_topic').value
        replay_active_topic = self.get_parameter('replay_active_topic').value
        self._record_active_pub = self.create_publisher(
            Bool,
            record_active_topic,
            LATCHED_BOOL_QOS,
        )
        self._replay_active_pub = self.create_publisher(
            Bool,
            replay_active_topic,
            LATCHED_BOOL_QOS,
        )
        self._record_active_pub.publish(Bool(data=False))
        self._replay_active_pub.publish(Bool(data=False))

        self.create_subscription(
            Bool,
            estop_status_topic,
            lambda msg: self._on_estop_change(msg.data),
            LATCHED_BOOL_QOS,
        )

        self.create_service(SetBool, 'record', self._record_cb)
        self.create_service(SetBool, 'replay', self._replay_cb)

        self._timer = self.create_timer(1.0 / publish_rate, self._on_timer)
        self.get_logger().info(
            f"record_replay_node ready: '/record' -> {self._recordings_dir}/<timestamp>/, "
            f"'/replay' -> '{output_topic}'"
        )

    def _declare_parameters(self) -> None:
        # src:// resolves via ament_index (see _resolve_package_uri) - stable regardless of
        # CWD or username, unlike a bare relative/absolute path.
        self.declare_parameter('recordings_dir', 'src://so_arm_ros2/so_arm_bringup/recordings')
        self.declare_parameter('joint_states_topic', 'joint_states')
        # Name of the state_interfaces_broadcaster controller; its <name>/names and
        # <name>/values are recorded.
        self.declare_parameter('state_interfaces_topic', 'state_interfaces_broadcaster')
        self.declare_parameter('tf_topic', 'tf')
        self.declare_parameter('estop_status_topic', 'emergency_stop_active')
        self.declare_parameter('output_topic', 'joint_commands_replay')
        self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('publish_rate', 50.0)
        # 0 = loop forever (until paused or e-stopped), N>0 = exactly N total passes. Read once
        # at startup - not a live-settable parameter.
        self.declare_parameter('replay_loops', 1)
        self.declare_parameter('record_active_topic', 'record_active')
        self.declare_parameter('replay_active_topic', 'replay_active')

    def _on_estop_change(self, value: bool) -> None:
        self._estop_active = value
        if not value:
            return
        # Recording deliberately keeps running through e-stop: hand-guiding (backdriving) the
        # arm for kinesthetic teaching requires torque off, i.e. e-stop engaged, mid-recording.
        if self._recorder.is_recording:
            self.get_logger().info('Emergency stop engaged mid-recording - recording continues')
        self._abort_replay('emergency stop engaged')

    # ── recording ──────────────────────────────────────────────────────────────

    def _on_joint_states_raw(self, raw: bytes) -> None:
        self._recorder.write(self._joint_states_topic, raw, self.get_clock().now().nanoseconds)

    def _on_state_names_raw(self, raw: bytes) -> None:
        self._state_names_raw = raw
        self._recorder.write(self._state_names_topic, raw, self.get_clock().now().nanoseconds)

    def _on_state_values_raw(self, raw: bytes) -> None:
        self._recorder.write(self._state_values_topic, raw, self.get_clock().now().nanoseconds)

    def _on_tf_raw(self, raw: bytes) -> None:
        self._recorder.write(self._tf_topic, raw, self.get_clock().now().nanoseconds)

    def _stop_recording(self) -> None:
        bag_dir = self._recorder.stop()
        if bag_dir is not None:
            self.get_logger().info(f"Recording saved to '{bag_dir}'")
            self._record_active_pub.publish(Bool(data=False))

    def _record_cb(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            if self._recorder.is_recording:
                response.success = True
                response.message = f"Already recording to '{self._recorder.bag_dir}'"
                return response
            # Deliberately allowed during e-stop: kinesthetic teaching needs torque off to
            # hand-guide the arm. /replay stays gated on e-stop below.
            if self._playback.segment_start is not None:
                response.success = False
                response.message = 'Cannot start recording: a replay is in progress'
                return response
            ok, message = self._recorder.start()
            response.success = ok
            response.message = message
            if ok:
                self.get_logger().info(message)
            else:
                self.get_logger().error(message)
            if ok:
                if self._state_names_raw is not None:
                    self._recorder.write(
                        self._state_names_topic,
                        self._state_names_raw,
                        self.get_clock().now().nanoseconds,
                    )
                self._record_active_pub.publish(Bool(data=True))
            return response

        if not self._recorder.is_recording:
            response.success = True
            response.message = 'Not recording'
            return response
        bag_dir = self._recorder.bag_dir
        self._stop_recording()
        response.success = True
        response.message = f"Recording saved to '{bag_dir}'"
        return response

    # ── replay ─────────────────────────────────────────────────────────────────

    def _self_set_active(self, value: bool) -> None:
        """Update replay state through its service so observers receive the transition."""
        if not self._self_client.service_is_ready():
            return
        request = SetBool.Request()
        request.data = value
        self._self_client.call_async(request)  # fire-and-forget: never awaited, so no deadlock

    def _abort_replay(self, reason: str) -> None:
        if self._playback.messages is None or self._playback.completed:
            return
        self._playback.abort()
        self.get_logger().warning(f'Replay aborted: {reason}')
        self._replay_active_pub.publish(Bool(data=False))
        self._self_set_active(False)

    def _on_timer(self) -> None:
        result = self._playback.advance(self.get_clock().now().nanoseconds * 1e-9)
        if result is None:
            return  # nothing loaded, or paused/stopped
        sample, _looped, finished = result

        try:
            name_to_position = joint_positions(sample)
            positions = [name_to_position[name] for name in self._joint_names]
        except (KeyError, ValueError) as exc:
            self.get_logger().warning(
                f'Invalid recorded sample: {exc} - skipping tick',
                throttle_duration_sec=5.0,
            )
        else:
            out = JointState()
            out.header.stamp = self.get_clock().now().to_msg()
            out.name = list(self._joint_names)
            out.position = positions
            self._pub.publish(out)

        if finished:
            self.get_logger().info('Replay complete')
            self._replay_active_pub.publish(Bool(data=False))
            self._self_set_active(False)

    def _replay_cb(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if request.data:
            if self._estop_active:
                response.success = False
                response.message = 'Cannot start replay: emergency stop is engaged'
                return response
            if self._recorder.is_recording:
                response.success = False
                response.message = 'Cannot start replay: a recording is in progress'
                return response

            if self._playback.messages is None or self._playback.completed:
                ok, message = self._playback.load_latest(
                    self._recordings_dir,
                    self._joint_states_topic,
                )
                if not ok:
                    response.success = False
                    response.message = message
                    return response
                self._playback.arm()
            else:
                message = 'Replay resumed'

            self._playback.start(self.get_clock().now().nanoseconds * 1e-9)
            self._replay_active_pub.publish(Bool(data=True))
            response.success = True
            response.message = message
            self.get_logger().info(response.message)
            return response

        if self._playback.segment_start is None:
            response.success = True
            response.message = (
                'Replay already paused' if self._playback.messages is not None else 'Not replaying'
            )
            return response
        self._playback.pause(self.get_clock().now().nanoseconds * 1e-9)
        self._replay_active_pub.publish(Bool(data=False))
        response.success = True
        response.message = 'Replay paused'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RecordReplayNode()
    spin_and_shutdown(node)


if __name__ == '__main__':
    main()
