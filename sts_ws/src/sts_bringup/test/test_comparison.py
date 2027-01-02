# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check that the comparison finds every kind of difference."""

from copy import deepcopy
from types import SimpleNamespace

from nav_msgs.msg import Odometry
import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from sts_bringup.compare_recordings import compare, main, read
from sts_bringup.comparison import differing_field, first_difference
from sts_bringup.graph import INPUTS, TOPICS
from sts_interfaces.msg import ActorState, ActorStateArray, BrakeEvent, EgoState, ScenarioWindow

ODOMETRY, ACTORS = INPUTS
EGO, EVENTS, WINDOWS = TOPICS[2:]
TYPES = {ODOMETRY: Odometry, ACTORS: ActorStateArray, EGO: EgoState, EVENTS: BrakeEvent,
         WINDOWS: ScenarioWindow}


@pytest.mark.parametrize('first, second, index', [
    ('abc', 'abc', None), ('', '', None), ('abc', 'axc', 1), ('abc', 'ab', 2), ('ab', 'abc', 2),
    ('abc', 'bac', 0), ('', 'a', 0), ('abc', 'bc', 0)])
def test_first_difference(first, second, index):
    """Find a changed, missing, extra or moved entry."""
    assert first_difference(first, second, lambda a, b: a == b) == index


def run():
    """Build a short run with some content on each topic."""
    messages = {}
    for topic, kind in TYPES.items():
        messages[topic] = [kind() for _ in range(3)]
        for index, message in enumerate(messages[topic]):
            message.header.stamp.sec = 7 + index
    for message in messages[ACTORS]:
        message.actors = [ActorState(track_id=1), ActorState(track_id=2)]
    for message in messages[WINDOWS]:
        message.ego_states = [EgoState(), EgoState()]
    return messages


def change(topic, edit):
    """Edit the second message of one topic."""
    def apply(messages):
        edit(messages[topic][1])
    return apply


@pytest.mark.parametrize('edit, topic, text', [
    (change(ODOMETRY, lambda m: setattr(m.twist.twist.linear, 'x', 1e-12)), ODOMETRY,
     'message 2 at source time 8.000000000: twist.twist.linear.x: 0.0 and 1e-12'),
    (change(ODOMETRY, lambda m: m.pose.covariance.__setitem__(35, 1.)), ODOMETRY,
     'pose.covariance[35]: '),
    (change(ACTORS, lambda m: setattr(m.actors[1].position, 'y', 3.5)), ACTORS,
     'actors[1].position.y: 0.0 and 3.5'),
    (change(ACTORS, lambda m: m.actors.pop()), ACTORS, 'actors has 2 and 1 entries'),
    (change(EGO, lambda m: setattr(m, 'jerk_valid', True)), EGO, 'jerk_valid: False and True'),
    (change(EVENTS, lambda m: setattr(m.end_time, 'nanosec', 1)), EVENTS, 'end_time.nanosec'),
    (change(WINDOWS, lambda m: setattr(m.ego_states[1], 'velocity_valid', True)), WINDOWS,
     'ego_states[1].velocity_valid'),
    (lambda m: m[EGO].pop(), EGO, 'message 3 at source time 9.000000000 exists only in the first'),
    (lambda m: m[EVENTS].append(deepcopy(m[EVENTS][0])), EVENTS,
     'message 4 at source time 7.000000000 exists only in the second'),
    (lambda m: m[EGO].reverse(), EGO, 'message 1 at source time 7.000000000: header.stamp.sec')])
def test_every_difference_is_named(edit, topic, text):
    """Report the topic, the source time and the field, and only the changed topic."""
    other = run()
    edit(other)
    lines, same = compare(run(), other)
    assert not same
    different = [line for line in lines if line.startswith('DIFFERENT')]
    assert len(different) == 1 and topic in different[0] and text in different[0]


def test_equal_runs():
    """Accept equal runs, also without events, and equal missing numbers."""
    first, second = run(), run()
    for messages in (first, second):
        messages[EVENTS].clear()
        messages[WINDOWS].clear()
        messages[EGO][0].longitudinal_jerk_mps3 = float('nan')
    lines, same = compare(first, second)
    assert same and len(lines) == len(TOPICS)


@pytest.mark.parametrize('topic', INPUTS)
@pytest.mark.parametrize('both', [False, True])
def test_missing_input_is_not_equal(topic, both):
    """Refuse to call two runs equal when there was nothing to compare."""
    first, second = run(), run()
    second[topic].clear()
    if both:
        first[topic].clear()
    lines, same = compare(first, second)
    assert not same and any('nothing to compare' in line and topic in line for line in lines)


def test_arrays_of_other_types_are_compared():
    """Compare nested lists by content."""
    assert differing_field([1, 2], (1, 2)) is None
    assert differing_field(SimpleNamespace(a=1), SimpleNamespace(a=2)) is not None


def write(path, messages):
    """Write a small recording."""
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    for number, (topic, kind) in enumerate(TYPES.items()):
        package, folder = kind.__module__.split('.')[:2]
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=number, name=topic, type=f'{package}/{folder}/{kind.__name__}',
            serialization_format='cdr'))
        for index, message in enumerate(messages[topic]):
            writer.write(topic, serialize_message(message), index)


def test_command(tmp_path, monkeypatch, capsys):
    """Read real files and set the exit code for equal, different and unreadable runs."""
    other = run()
    other[EGO][1].longitudinal_velocity_mps = 2.
    for name, messages in (('a', run()), ('b', run()), ('c', other)):
        write(tmp_path / name, messages)
    assert read(str(tmp_path / 'a')) == run()
    for second, code, text in (('b', 0, 'The runs are equal.'),
                               ('c', 1, 'longitudinal_velocity_mps: 0.0 and 2.0'),
                               ('missing', 1, 'Cannot compare the recordings')):
        monkeypatch.setattr('sys.argv', ['compare', str(tmp_path / 'a'), str(tmp_path / second)])
        assert main() == code
        captured = capsys.readouterr()
        assert text in captured.out + captured.err
