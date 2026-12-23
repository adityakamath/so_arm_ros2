#!/usr/bin/env python3
"""
Record demonstrations as episodes (one MCAP each) in a dataset folder, LeRobot style.

A session is opened once (`session/start`); inside it `episode/start` and `episode/end` record
episodes, each with an `episode.json` manifest. The streams (state, action, cameras, status
topics) come from the source profile in config/record_replay.yaml; messages are stored raw with
their receive time and resampled later by the converter to the dataset's fps.
"""

import os
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState
from so_arm_bringup import episodes
from so_arm_bringup.replay import read_positions, ReplayRun
from so_arm_control.utilities.ros import LATCHED_BOOL_QOS, require_parameter, spin_and_shutdown
from so_arm_interfaces.srv import EndEpisode, ReplayEpisode, StartEpisode, StartSession
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger


class EpisodeWriter:
    """Writes one rosbag2 (mcap) folder; topics are (name, type) pairs."""

    def __init__(self, uri: str, topics: list[tuple[str, str]]):
        self._uri = uri
        self._topics = topics
        self._writer = None

    @property
    def is_open(self) -> bool:
        return self._writer is not None

    def open(self) -> str | None:
        """Open the bag; return an error message or None."""
        writer = rosbag2_py.SequentialWriter()
        try:
            writer.open(
                rosbag2_py.StorageOptions(uri=self._uri, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'),
            )
        except RuntimeError as error:
            return f"cannot open bag '{self._uri}': {error}"
        for index, (name, msg_type) in enumerate(self._topics):
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=index, name=name, type=msg_type, serialization_format='cdr'
                )
            )
        self._writer = writer
        return None

    def write(self, topic: str, raw: bytes, timestamp: int) -> None:
        if self._writer is not None:
            self._writer.write(topic, raw, timestamp)

    def close(self) -> None:
        if self._writer is not None:
            self._writer.close()
            self._writer = None


def resolve_dir(value: str) -> str:
    """Resolve 'src://<repo>/<sub>' (the workspace source tree) and 'package://<pkg>/<sub>'."""
    if value.startswith('package://'):
        pkg, _, sub = value.removeprefix('package://').partition('/')
        return os.path.join(get_package_share_directory(pkg), sub)
    if value.startswith('src://'):
        root = os.path.dirname(os.path.dirname(get_package_prefix('so_arm_bringup')))
        return os.path.join(root, 'src', value.removeprefix('src://'))
    return value


def git_revision(path: str) -> str | None:
    try:
        out = subprocess.run(
            ['git', '-C', path, 'rev-parse', '--short', 'HEAD'],
            capture_output=True,
            text=True,
            timeout=2,
        )
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


class RecordReplayNode(Node):
    """Sessions and episodes as services; streams written raw to one MCAP per episode."""

    def __init__(self, parameter_overrides: list | None = None):
        super().__init__('record_replay_node', parameter_overrides=parameter_overrides)
        self._declare_parameters()
        self._datasets_dir = resolve_dir(self.get_parameter('datasets_dir').value)
        self._fps = int(self.get_parameter('fps').value)
        self._source = str(self.get_parameter('source').value)
        self._joint_names = require_parameter(self, 'joint_names', array=True)
        self._model = str(self.get_parameter('model').value)
        self._six_dof = bool(self.get_parameter('six_dof').value)
        self._episode_time = float(self.get_parameter('episode_time_s').value)

        action_param = f'{self._source}.action_topic'
        if not self.has_parameter(action_param):
            raise RuntimeError(f"unknown source '{self._source}' (no {action_param})")
        self._streams = episodes.build_streams(
            self.get_parameter('state_topic').value,
            self.get_parameter(action_param).value,
            episodes.split_topics(self.get_parameter('aux_topics').value),
            episodes.split_topics(self.get_parameter('image_topics').value),
            episodes.split_topics(self.get_parameter('camera_info_topics').value),
            episodes.split_topics(self.get_parameter('status_topics').value),
        )
        for stream in self._streams:
            stream.topic = self.resolve_topic_name(stream.topic)

        self._state = episodes.RecorderState()
        self._writer: EpisodeWriter | None = None
        self._manifest: dict = {}
        self._latched_raw: dict[str, bytes] = {}
        self._wall_start = 0.0

        for stream in self._streams:
            self.create_subscription(
                get_message(stream.type),
                stream.topic,
                lambda raw, s=stream: self._on_raw(s, raw),
                LATCHED_BOOL_QOS if stream.latched else qos_profile_sensor_data,
                raw=True,
            )

        self._episode_pub = self.create_publisher(Bool, 'episode_active', LATCHED_BOOL_QOS)
        self._session_pub = self.create_publisher(Bool, 'session_active', LATCHED_BOOL_QOS)
        self._status_pub = self.create_publisher(DiagnosticStatus, 'recorder_status', 10)
        self._episode_pub.publish(Bool(data=False))
        self._session_pub.publish(Bool(data=False))

        self.create_service(StartSession, 'session/start', self._session_start_cb)
        self.create_service(Trigger, 'session/stop', self._session_stop_cb)
        self.create_service(StartEpisode, 'episode/start', self._episode_start_cb)
        self.create_service(EndEpisode, 'episode/end', self._episode_end_cb)
        self.create_timer(0.5, self._on_timer)
        self._init_replay()
        self._init_switches()

        self.get_logger().info(
            f"record_replay_node ready: source '{self._source}', "
            f'{len(self._streams)} streams, datasets in {self._datasets_dir}'
        )
        dataset = str(self.get_parameter('dataset').value)
        if dataset:
            self._open_session(dataset)

    def _declare_parameters(self) -> None:
        self.declare_parameter('datasets_dir', 'src://so_arm_ros2/so_arm_bringup/recordings')
        # Dataset, task and replay episode are set as parameters; the SetBool services read them.
        self.declare_parameter('dataset', '')  # also opens a session on it at start-up
        self.declare_parameter('task', '')
        self.declare_parameter('replay_episode', -1)  # -1 = the newest saved episode
        self.declare_parameter('fps', 30)  # the converter's rate; stored in every manifest
        self.declare_parameter('source', 'leader')
        self.declare_parameter('model', 'so101')
        self.declare_parameter('six_dof', False)
        self.declare_parameter('joint_names', Parameter.Type.STRING_ARRAY)
        self.declare_parameter('episode_time_s', 0.0)  # 0 = until episode/end
        self.declare_parameter('state_topic', 'joint_states')
        for source in ('leader', 'ext', 'moveit'):
            self.declare_parameter(f'{source}.action_topic', '')
        # Comma-separated topics ("topic" or "topic:pkg/msg/Type"): ROS cannot type an empty list.
        self.declare_parameter('aux_topics', 'joint_commands')
        self.declare_parameter('image_topics', '')
        self.declare_parameter('camera_info_topics', '')
        self.declare_parameter('status_topics', 'moveit_active,use_leader_active,fallback_active')
        self.declare_parameter('replay.topic', 'joint_commands_ext')
        self.declare_parameter('replay.yield_topic', 'replay_active')  # teleop_ik_node yields
        self.declare_parameter('replay.rate_hz', 50.0)
        self.declare_parameter('replay.tolerance', 0.05)  # rad to the first sample before playing
        self.declare_parameter('replay.max_prepare_s', 15.0)
        # The first sample is published this long before the source is switched to `ext`: the
        # leader watchdog follows an input only after resume_after (2 s) of steady messages.
        self.declare_parameter('replay.preroll_s', 2.5)

    # ── streams ────────────────────────────────────────────────────────────────

    def _on_raw(self, stream: episodes.Stream, raw: bytes) -> None:
        now = self.get_clock().now().nanoseconds
        if stream.latched:
            self._latched_raw[stream.topic] = raw  # re-written when the next episode opens
        if self._writer is not None and self._writer.is_open:
            self._writer.write(stream.topic, raw, now)
            counts = self._state.counts
            counts[stream.topic] = counts.get(stream.topic, 0) + 1

    # ── session and episode services ───────────────────────────────────────────

    def _open_session(self, dataset: str) -> tuple[bool, str, str]:
        bad = episodes.check_dataset_name(dataset)
        if bad:
            return False, bad, ''
        store = episodes.DatasetStore(
            self._datasets_dir,
            dataset,
            self._fps,
            {'robot': self._robot_info(), 'source': self._source},
        )
        ok, message = self._state.start_session(store)
        if ok:
            self._session_pub.publish(Bool(data=True))
            self.get_logger().info(message)
        return ok, message, store.path if ok else ''

    def _session_start_cb(self, request, response):
        response.success, response.message, response.path = self._open_session(request.dataset)
        return response

    def _session_stop_cb(self, request, response):
        if self._state.in_episode:
            self._close_episode('discarded')
        response.success, response.message = self._state.stop_session()
        if response.success:
            self._session_pub.publish(Bool(data=False))
        return response

    def _episode_start_cb(self, request, response):
        response.success, response.message = self._state.start_episode(request.task, time.time())
        if not response.success:
            return response
        index = self._state.index
        store = self._state.store
        self._wall_start = time.time()
        self._manifest = episodes.build_manifest(
            index,
            request.task,
            self._fps,
            self._source,
            list(self._joint_names),
            self._streams,
            self._robot_info(),
            self._wall_start,
        )
        self._manifest['software'] = {'so_arm_ros2': git_revision(os.path.dirname(__file__))}
        store.write_manifest(index, self._manifest)
        writer = EpisodeWriter(store.bag_uri(index), [(s.topic, s.type) for s in self._streams])
        error = writer.open()
        if error:
            self._state.end_episode('discarded')
            store.discard(index)
            response.success, response.message = False, error
            return response
        self._writer = writer
        for topic, raw in self._latched_raw.items():  # the status as the episode begins
            self._writer.write(topic, raw, self.get_clock().now().nanoseconds)
        self._episode_pub.publish(Bool(data=True))
        response.episode_index = index
        self.get_logger().info(f"episode {index} started: '{request.task}'")
        return response

    def _episode_end_cb(self, request, response):
        outcome = request.outcome or 'success'
        if outcome not in episodes.OUTCOMES:
            response.success, response.message = False, f"outcome must be one of {episodes.OUTCOMES}"
            return response
        if not self._state.in_episode:
            response.success, response.message = False, 'no episode is open'
            return response
        response.path = self._close_episode(outcome) or ''
        response.success, response.message = True, f'episode closed as {outcome}'
        return response

    def _close_episode(self, outcome: str) -> str | None:
        """Close the open episode; return its folder, or None if it was discarded."""
        store = self._state.store
        index = self._state.index
        counts = dict(self._state.counts)
        if self._writer is not None:
            self._writer.close()
            self._writer = None
        self._state.end_episode(outcome)
        self._episode_pub.publish(Bool(data=False))
        if outcome == 'discarded':
            moved = store.discard(index)
            self.get_logger().info(f'episode {index} discarded ({moved})')
            return None
        # A stream with no messages is a silent failure (a wrong topic or QoS): say so.
        empty = [s.topic for s in self._streams if s.role != 'status' and not counts.get(s.topic)]
        self._manifest.update(
            outcome=outcome,
            duration_s=round(time.time() - self._wall_start, 3),
            message_counts=counts,
            empty_streams=empty,
        )
        store.write_manifest(index, self._manifest)
        self.get_logger().info(f'episode {index} saved as {outcome}: {counts}')
        if empty:
            self.get_logger().warning(f'episode {index}: no messages on {empty}')
        return store.episode_dir(index)

    # ── replay ─────────────────────────────────────────────────────────────────

    def _init_replay(self) -> None:
        self._run: ReplayRun | None = None
        self._replay_index = -1
        self._restore: tuple[bool, bool] = (False, False)  # (moveit, use_leader) before replay
        self._restoring = False
        self._switch_at: float | None = None  # when the source is switched to ext
        self._pending_steps: list = []
        self._switched = False
        self._seen: dict[str, object] = {}
        self._measured: dict[str, float] = {}
        self._replay_joints: list[str] = []
        self._replay_pub = self.create_publisher(
            JointState, self.get_parameter('replay.topic').value, 10
        )
        self._yield_pub = self.create_publisher(
            Bool, self.get_parameter('replay.yield_topic').value, LATCHED_BOOL_QOS
        )
        self._yield_pub.publish(Bool(data=False))
        self._moveit_client = self.create_client(SetBool, 'moveit')
        self._use_leader_client = self.create_client(SetBool, 'use_leader')
        for topic in ('moveit_active', 'use_leader_active', 'emergency_stop_active'):
            self.create_subscription(
                Bool, topic, lambda msg, t=topic: self._on_flag(t, msg.data), LATCHED_BOOL_QOS
            )
        self.create_subscription(
            String,
            'active_joint_input',
            lambda msg: self._seen.__setitem__('active_joint_input', msg.data),
            LATCHED_BOOL_QOS,
        )
        self.create_subscription(
            JointState, self.get_parameter('state_topic').value, self._on_measured, 10
        )
        rate = float(self.get_parameter('replay.rate_hz').value)
        self.create_service(ReplayEpisode, 'replay/start', self._replay_start_cb)
        self.create_service(Trigger, 'replay/stop', self._replay_stop_cb)
        self.create_timer(1.0 / rate, self._on_replay_tick)

    def _on_flag(self, topic: str, value: bool) -> None:
        self._seen[topic] = value
        if topic == 'emergency_stop_active' and value:
            self._end_replay('emergency stop')

    def _on_measured(self, msg: JointState) -> None:
        self._measured = dict(zip(msg.name, msg.position))

    def _replay_start_cb(self, request, response):
        refusal = self._replay_refusal(request.dataset)
        if refusal is None:
            try:
                run, index = self._load_replay(request.dataset, request.episode)
            except (OSError, ValueError, KeyError, RuntimeError) as error:
                refusal = f'cannot load the episode: {error}'
        if refusal:
            response.success, response.message = False, refusal
            return response
        self._run, self._replay_index = run, index
        self._restore = (bool(self._seen['moveit_active']), bool(self._seen['use_leader_active']))
        self._yield_pub.publish(Bool(data=True))
        self._pending_steps = []
        if self._restore[0]:
            self._pending_steps.append((self._moveit_client, False))  # true = MoveIt in control
        if self._restore[1]:
            self._pending_steps.append((self._use_leader_client, False))
        preroll = float(self.get_parameter('replay.preroll_s').value)
        self._switch_at = time.monotonic() + preroll
        self._switched = False
        self.get_logger().info(f'replay of episode {index} started ({run.duration:.1f} s)')
        response.success, response.message = True, f'replaying episode {index}'
        return response

    def _replay_refusal(self, dataset: str) -> str | None:
        if self._run is not None or self._restoring:
            return 'a replay is already running'
        if self._state.in_episode:
            return 'an episode is being recorded'
        bad = episodes.check_dataset_name(dataset)
        if bad:
            return bad
        flags = ('moveit_active', 'use_leader_active')
        if not all(isinstance(self._seen.get(t), bool) for t in flags):
            return 'the follower stack is not up (no moveit_active / use_leader_active)'
        if not (self._moveit_client.service_is_ready() and self._use_leader_client.service_is_ready()):
            return 'the follower stack is not up (no moveit / use_leader service)'
        if self._seen.get('emergency_stop_active'):
            return 'emergency stop is active'
        return None

    def _load_replay(self, dataset: str, episode: int) -> tuple[ReplayRun, int]:
        store = episodes.DatasetStore(self._datasets_dir, dataset, self._fps)
        if not os.path.isdir(store.path):
            raise RuntimeError(f"no dataset '{dataset}'")
        indices = store.indices()
        index = indices[-1] if episode < 0 and indices else episode
        if index not in indices:
            raise RuntimeError(f'no episode {episode} in {dataset}')
        manifest = store.read_manifest(index)
        joints = list(manifest['joint_names'])
        if joints != list(self._joint_names):
            raise RuntimeError('the episode has other joints than this arm')
        topic = manifest['action_topic'] if manifest.get('action') == 'topic' else None
        topic = topic or manifest['state_topic']
        times, rows = read_positions(store.bag_uri(index), topic, joints)
        if not rows:
            raise RuntimeError(f'no samples on {topic}')
        self._replay_joints = joints
        run = ReplayRun(
            times,
            rows,
            tolerance=float(self.get_parameter('replay.tolerance').value),
            max_prepare_s=float(self.get_parameter('replay.max_prepare_s').value),
        )
        return run, index

    def _run_steps(self, steps: list, then) -> None:
        """Call the SetBool services one after the other without blocking the executor."""
        if not steps:
            if then:
                then()
            return
        (client, value), rest = steps[0], steps[1:]
        if not client.service_is_ready():
            self.get_logger().error(f"service '{client.srv_name}' is not available")
            self._run_steps(rest, then)
            return
        future = client.call_async(SetBool.Request(data=value))

        def done(finished):
            result = finished.result()
            if result is None or not result.success:
                message = result.message if result else 'no answer'
                self.get_logger().warning(f'{client.srv_name}({value}) refused: {message}')
            self._run_steps(rest, then)

        future.add_done_callback(done)

    def _replay_stop_cb(self, request, response):
        if self._run is None:
            response.success, response.message = False, 'no replay is running'
            return response
        self._end_replay('stopped')
        response.success, response.message = True, 'replay stopped'
        return response

    def _end_replay(self, reason: str) -> None:
        """Stop publishing and give the follower back to its previous source."""
        run = self._run
        if run is None:
            return
        self._run = None
        if run.phase != 'finished' and run.phase != 'failed':
            run.abort(reason)
        failed = run.phase == 'failed'
        log = self.get_logger().warning if failed else self.get_logger().info
        log(f'replay of episode {self._replay_index} ended: {run.reason or run.phase}')
        moveit, use_leader = self._restore
        # use_leader is refused while MoveIt is in control, so it is set back first.
        steps = [(self._use_leader_client, True)] if use_leader else []
        if moveit:
            steps.append((self._moveit_client, True))
        if not self._switched:
            steps = []  # the source was never switched
        self._switch_at, self._pending_steps, self._switched = None, [], False
        self._restoring = True

        def finish():
            self._restoring = False
            self._yield_pub.publish(Bool(data=False))

        self._run_steps(steps, finish)

    def _on_replay_tick(self) -> None:
        run = self._run
        if run is None:
            return
        if self._switch_at is not None and time.monotonic() >= self._switch_at:
            self._switch_at, self._switched = None, True
            self._run_steps(self._pending_steps, None)
        joints = self._replay_joints
        measured = [self._measured[j] for j in joints] if all(j in self._measured for j in joints) else None
        engaged = self._seen.get('active_joint_input') == 'ext'
        command, status = run.tick(time.monotonic(), measured, engaged)
        if command is not None:
            msg = JointState(name=joints, position=command)
            msg.header.stamp = self.get_clock().now().to_msg()
            self._replay_pub.publish(msg)
        if status == 'finished' or status.startswith('failed'):
            self._end_replay(status)

    # ── SetBool services (buttons); dataset, task and replay_episode are parameters ─────

    def _init_switches(self) -> None:
        self.add_on_set_parameters_callback(self._check_parameters)
        for name, callback in (
            ('session', self._session_switch),
            ('episode', self._episode_switch),
            ('replay', self._replay_switch),
            ('episode/accept', lambda r: self._finish_episode(r, 'success')),
            ('episode/fail', lambda r: self._finish_episode(r, 'failure')),
            ('episode/discard', lambda r: self._finish_episode(r, 'discarded')),
        ):
            self.create_service(
                SetBool, name, lambda req, res, cb=callback: self._answer(res, cb(req))
            )

    @staticmethod
    def _answer(response, result):
        response.success, response.message = result
        return response

    def _check_parameters(self, params) -> SetParametersResult:
        for param in params:
            if param.name == 'dataset' and param.value:
                bad = episodes.check_dataset_name(param.value)
                if bad:
                    return SetParametersResult(successful=False, reason=bad)
            if param.name == 'replay_episode' and param.value < -1:
                return SetParametersResult(successful=False, reason='replay_episode is -1 or more')
        return SetParametersResult(successful=True)

    def _session_switch(self, request) -> tuple[bool, str]:
        if request.data:
            dataset = str(self.get_parameter('dataset').value)
            if not dataset:
                return False, "set the 'dataset' parameter first"
            ok, message, _ = self._open_session(dataset)
            return ok, message
        reply = self._session_stop_cb(Trigger.Request(), Trigger.Response())
        return reply.success, reply.message

    def _episode_switch(self, request) -> tuple[bool, str]:
        if request.data:
            task = str(self.get_parameter('task').value)
            reply = self._episode_start_cb(StartEpisode.Request(task=task), StartEpisode.Response())
            return reply.success, reply.message
        return self._finish_episode(request, 'success')

    def _finish_episode(self, request, outcome: str) -> tuple[bool, str]:
        if not request.data and outcome != 'success':
            return False, f"send true to end the episode as {outcome}"
        reply = self._episode_end_cb(EndEpisode.Request(outcome=outcome), EndEpisode.Response())
        return reply.success, reply.message

    def _replay_switch(self, request) -> tuple[bool, str]:
        if not request.data:
            reply = self._replay_stop_cb(Trigger.Request(), Trigger.Response())
            return reply.success, reply.message
        dataset = str(self.get_parameter('dataset').value)
        if not dataset:
            return False, "set the 'dataset' parameter first"
        episode = int(self.get_parameter('replay_episode').value)
        reply = self._replay_start_cb(
            ReplayEpisode.Request(dataset=dataset, episode=episode), ReplayEpisode.Response()
        )
        return reply.success, reply.message

    # ── status ─────────────────────────────────────────────────────────────────

    def _robot_info(self) -> dict:
        return {'model': self._model, 'six_dof': self._six_dof}

    def _on_timer(self) -> None:
        state = self._state
        if (
            state.in_episode
            and self._episode_time > 0
            and time.time() - self._wall_start >= self._episode_time
        ):
            self.get_logger().info('episode time reached')
            self._close_episode('success')
        message = 'idle'
        if state.in_episode:
            message = f'recording episode {state.index}'
        elif self._run is not None:
            message = f'replaying episode {self._replay_index} ({self._run.phase})'
        elif state.in_session:
            message = 'session open'
        status = DiagnosticStatus(level=DiagnosticStatus.OK, name='recorder', message=message)
        status.values = [
            KeyValue(key='dataset', value=state.store.name if state.in_session else ''),
            KeyValue(key='episode', value=str(state.index) if state.in_episode else ''),
            KeyValue(
                key='elapsed_s',
                value=f'{time.time() - self._wall_start:.1f}' if state.in_episode else '0',
            ),
            KeyValue(key='messages', value=str(sum(state.counts.values()))),
        ]
        self._status_pub.publish(status)

    def destroy_node(self):
        state = getattr(self, '_state', None)
        if state is not None and state.in_episode:
            self._close_episode('discarded')  # never leave an unfinished episode as saved
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    spin_and_shutdown(RecordReplayNode())


if __name__ == '__main__':
    main()
