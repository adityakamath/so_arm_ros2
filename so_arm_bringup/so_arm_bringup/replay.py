"""Replay of a recorded joint stream: reading it from an episode and the tick-by-tick run."""

from bisect import bisect_right
from dataclasses import dataclass, field


def read_positions(bag_uri: str, topic: str, joint_names: list[str]) -> tuple[list, list]:
    """Read one JointState topic of an episode bag as (seconds from the first message, rows)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_uri, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    stamps, rows = [], []
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name != topic:
            continue
        msg = deserialize_message(data, JointState)
        by_name = dict(zip(msg.name, msg.position))
        if all(joint in by_name for joint in joint_names):
            stamps.append(stamp)
            rows.append([by_name[joint] for joint in joint_names])
    return [(stamp - stamps[0]) * 1e-9 for stamp in stamps], rows


def interpolate(times: list[float], rows: list[list[float]], t: float) -> list[float]:
    """Linear interpolation of the rows at time t, held at the first and last row."""
    if t <= times[0]:
        return list(rows[0])
    if t >= times[-1]:
        return list(rows[-1])
    upper = bisect_right(times, t)
    t0, t1 = times[upper - 1], times[upper]
    weight = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
    return [a + weight * (b - a) for a, b in zip(rows[upper - 1], rows[upper])]


@dataclass
class ReplayRun:
    """Moves to the first sample, then plays the rows at their recorded timing.

    tick() returns (command, status): status is 'preparing', 'playing', 'finished' or
    'failed: <reason>'. A command of None means nothing is to be published.
    """

    times: list
    rows: list
    tolerance: float = 0.05  # rad, max joint error to the first sample before the clock starts
    max_prepare_s: float = 15.0
    hold_s: float = 0.3  # last sample kept this long so the arm settles
    phase: str = 'preparing'
    reason: str = ''
    _start: float | None = field(default=None, repr=False)
    _play_start: float = field(default=0.0, repr=False)

    @property
    def duration(self) -> float:
        return self.times[-1]

    def tick(self, now: float, measured: list | None, engaged: bool):
        if self.phase in ('finished', 'failed'):
            return None, self.phase
        if self._start is None:
            self._start = now
        if self.phase == 'preparing':
            if now - self._start > self.max_prepare_s:
                return self._fail('the arm did not reach the first sample in time')
            at_start = (
                engaged
                and measured is not None
                and max(abs(m - r) for m, r in zip(measured, self.rows[0])) <= self.tolerance
            )
            if not at_start:
                return list(self.rows[0]), 'preparing'
            self.phase, self._play_start = 'playing', now
        if not engaged:
            return self._fail('the follower stopped following the replay input')
        elapsed = now - self._play_start
        if elapsed >= self.duration + self.hold_s:
            self.phase = 'finished'
            return None, 'finished'
        return interpolate(self.times, self.rows, elapsed), 'playing'

    def abort(self, reason: str):
        return self._fail(reason)

    def _fail(self, reason: str):
        self.phase = 'failed'
        self.reason = reason
        return None, f'failed: {reason}'
