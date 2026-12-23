"""Recording sessions without ROS: dataset folders, episode indices, manifests, stream tables."""

from dataclasses import dataclass, field
import json
import os
import re
import time

OUTCOMES = ('success', 'failure', 'discarded')
_EPISODE_DIR = re.compile(r'^episode_(\d{6})$')
_DATASET_NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]*$')


def episode_name(index: int) -> str:
    return f'episode_{index:06d}'


def check_dataset_name(name: str) -> str | None:
    """Return why a dataset name is not usable as a folder name, or None."""
    if not _DATASET_NAME.match(name) or '..' in name:
        return f"invalid dataset name '{name}' (letters, digits, '_', '-' and '.' only)"
    return None


class DatasetStore:
    """A dataset folder: dataset.json plus one folder per episode."""

    def __init__(self, root: str, name: str, fps: int, defaults: dict | None = None):
        self.name = name
        self.path = os.path.join(root, name)
        self.fps = fps
        self._defaults = defaults or {}

    def open(self) -> str | None:
        """Create the folder and dataset.json; return an error message or None."""
        try:
            os.makedirs(self.path, exist_ok=True)
            meta = os.path.join(self.path, 'dataset.json')
            if os.path.isfile(meta):
                with open(meta, encoding='utf-8') as stream:
                    existing = json.load(stream)
                if existing.get('fps') != self.fps:
                    return (
                        f"dataset '{self.name}' was recorded at {existing.get('fps')} fps, "
                        f'not {self.fps}'
                    )
            else:
                self._dump(meta, {'name': self.name, 'fps': self.fps, **self._defaults})
        except (OSError, ValueError) as error:
            return f"cannot open dataset '{self.path}': {error}"
        return None

    def indices(self) -> list[int]:
        """Indices of the episodes on disk (discarded ones are renamed and not counted)."""
        found = []
        for entry in os.listdir(self.path):
            match = _EPISODE_DIR.match(entry)
            if match and os.path.isdir(os.path.join(self.path, entry)):
                found.append(int(match.group(1)))
        return sorted(found)

    def next_index(self) -> int:
        indices = self.indices()
        return indices[-1] + 1 if indices else 0

    def episode_dir(self, index: int) -> str:
        return os.path.join(self.path, episode_name(index))

    def bag_uri(self, index: int) -> str:
        """The rosbag2 folder of an episode (rosbag2 creates it itself)."""
        return os.path.join(self.episode_dir(index), 'bag')

    def write_manifest(self, index: int, manifest: dict) -> str:
        os.makedirs(self.episode_dir(index), exist_ok=True)
        path = os.path.join(self.episode_dir(index), 'episode.json')
        self._dump(path, manifest)
        return path

    def read_manifest(self, index: int) -> dict:
        with open(os.path.join(self.episode_dir(index), 'episode.json'), encoding='utf-8') as s:
            return json.load(s)

    def discard(self, index: int) -> str | None:
        """Move an episode aside so its index can be used again; return the new path."""
        source = self.episode_dir(index)
        if not os.path.isdir(source):
            return None
        base = f'{source}.discarded-{time.strftime("%Y%m%d-%H%M%S")}'
        target, number = base, 1
        while os.path.exists(target):  # a second discard within the same second
            number += 1
            target = f'{base}-{number}'
        os.rename(source, target)
        return target

    @staticmethod
    def _dump(path: str, data: dict) -> None:
        with open(path, 'w', encoding='utf-8') as stream:
            json.dump(data, stream, indent=2)
            stream.write('\n')


@dataclass
class Stream:
    """One recorded topic."""

    topic: str
    type: str
    role: str  # state, action, aux, image, camera_info, status
    latched: bool = False
    name: str = ''  # a camera's name ("wrist"), for the image and camera_info roles


def split_topics(text: str) -> list[str]:
    """Split a comma-separated parameter into topic entries."""
    return [entry.strip() for entry in text.split(',') if entry.strip()]


def parse_stream_list(entries: list[str], role: str, default_type: str, latched=False) -> list:
    """Turn ['topic', 'name=topic:pkg/msg/Type', ...] into Streams of one role."""
    streams = []
    for entry in entries:
        camera, _, rest = entry.rpartition('=')
        topic, _, msg_type = rest.partition(':')
        if not topic:
            raise ValueError(f"empty topic in '{entry}'")
        streams.append(Stream(topic, msg_type or default_type, role, latched, camera))
    return streams


def build_streams(
    state_topic: str,
    action_topic: str,
    aux_topics: list[str],
    image_topics: list[str],
    camera_info_topics: list[str],
    status_topics: list[str],
) -> list:
    """Return the streams of an episode; duplicate topics are refused."""
    joint = 'sensor_msgs/msg/JointState'
    streams = [Stream(state_topic, joint, 'state')]
    if action_topic:
        streams.append(Stream(action_topic, joint, 'action'))
    streams += parse_stream_list(aux_topics, 'aux', joint)
    streams += parse_stream_list(image_topics, 'image', 'sensor_msgs/msg/CompressedImage')
    streams += parse_stream_list(camera_info_topics, 'camera_info', 'sensor_msgs/msg/CameraInfo')
    streams += parse_stream_list(status_topics, 'status', 'std_msgs/msg/Bool', latched=True)
    for role in ('image', 'camera_info'):
        names = [s.name for s in streams if s.role == role]
        if any(not name for name in names) or len(set(names)) != len(names):
            raise ValueError(f"every {role} topic needs its own 'name=' prefix, e.g. wrist=topic")
    seen = set()
    for stream in streams:
        if stream.topic in seen:
            raise ValueError(f"topic '{stream.topic}' is listed twice")
        seen.add(stream.topic)
    return streams


def build_manifest(
    index: int,
    task: str,
    fps: int,
    source: str,
    joint_names: list[str],
    streams: list,
    robot: dict,
    start_wall: float,
) -> dict:
    """The episode.json written when an episode opens (updated when it closes)."""
    action = [s.topic for s in streams if s.role == 'action']
    cameras = {
        s.name: {
            'image_topic': s.topic,
            'camera_info_topic': next(
                (i.topic for i in streams if i.role == 'camera_info' and i.name == s.name), None
            ),
        }
        for s in streams
        if s.role == 'image'
    }
    return {
        'episode_index': index,
        'task': task,
        'fps': fps,
        'source': source,
        'joint_names': joint_names,
        'state_topic': next(s.topic for s in streams if s.role == 'state'),
        'action_topic': action[0] if action else None,
        'action': 'topic' if action else 'next_state',
        'cameras': cameras,
        'image_topics': [s.topic for s in streams if s.role == 'image'],
        'camera_info_topics': [s.topic for s in streams if s.role == 'camera_info'],
        'status_topics': [s.topic for s in streams if s.role == 'status'],
        'aux_topics': [s.topic for s in streams if s.role == 'aux'],
        'robot': robot,
        'start_time': start_wall,
        'start_time_iso': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(start_wall)),
        'outcome': None,
        'duration_s': None,
        'message_counts': {},
    }


@dataclass
class RecorderState:
    """Session and episode state machine; returns (ok, message), changes nothing on refusal."""

    store: DatasetStore | None = None
    index: int | None = None  # the open episode
    task: str = ''
    started: float = 0.0
    counts: dict = field(default_factory=dict)

    @property
    def in_session(self) -> bool:
        return self.store is not None

    @property
    def in_episode(self) -> bool:
        return self.index is not None

    def start_session(self, store: DatasetStore) -> tuple[bool, str]:
        if self.in_session:
            return False, f"a session is already open on '{self.store.name}'"
        error = store.open()
        if error:
            return False, error
        self.store = store
        return True, f"session open on '{store.name}' ({len(store.indices())} episodes)"

    def start_episode(self, task: str, now: float) -> tuple[bool, str]:
        if not self.in_session:
            return False, 'no session is open'
        if self.in_episode:
            return False, f'episode {self.index} is still open'
        self.index = self.store.next_index()
        self.task = task
        self.started = now
        self.counts = {}
        return True, f'episode {self.index} open'

    def end_episode(self, outcome: str) -> tuple[bool, str]:
        outcome = outcome or 'success'
        if outcome not in OUTCOMES:
            return False, f"outcome must be one of {OUTCOMES}, not '{outcome}'"
        if not self.in_episode:
            return False, 'no episode is open'
        self.index = None
        return True, outcome

    def stop_session(self) -> tuple[bool, str]:
        if not self.in_session:
            return False, 'no session is open'
        if self.in_episode:
            return False, f'episode {self.index} is still open: end it first'
        self.store = None
        return True, 'session closed'
