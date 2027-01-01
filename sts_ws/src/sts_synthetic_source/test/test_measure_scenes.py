# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check that the acceptance measurement cannot overlook a missing message."""

import measure_scenes
import pytest
from scene_reference import COUNT
from source_harness import Streams

COMPLETE = {'links': [{'received': COUNT}] * 3, 'warnings': 0}


def recording(missing_odometry=(), missing_actors=()):
    """Build a recording that lacks some samples."""
    streams = Streams.__new__(Streams)
    streams.odometry_index = [i for i in range(COUNT) if i not in missing_odometry]
    streams.actor_index = [i for i in range(COUNT) if i not in missing_actors]
    return streams


def test_complete_run_passes():
    """Accept a run in which everything arrived."""
    assert measure_scenes.lossless(recording(), COMPLETE)


@pytest.mark.parametrize('index', [0, 80, COUNT - 1])
@pytest.mark.parametrize('stream', ['missing_odometry', 'missing_actors'])
def test_missing_message_fails(stream, index):
    """Refuse a run with one message missing from either recorder."""
    assert not measure_scenes.lossless(recording(**{stream: [index]}), COMPLETE)


@pytest.mark.parametrize('link', range(3))
def test_missing_node_sample_fails(link):
    """Refuse a run in which one node received too little."""
    links = [{'received': COUNT - (i == link)} for i in range(3)]
    assert not measure_scenes.lossless(recording(), {'links': links, 'warnings': 0})


def test_warning_fails():
    """Refuse a run with an unexpected warning."""
    assert not measure_scenes.lossless(recording(), {**COMPLETE, 'warnings': 1})


def test_measured_run_reports_lost_messages(tmp_path, monkeypatch):
    """Drop one message of each stream from a real run and get a report, not a crash."""
    play = measure_scenes.play

    def lossy_play(*args):
        start, streams = play(*args)
        for records in (streams.actors, streams.actor_index):
            del records[80]
        # Sample 154 closes the window, so its sending time must be replaced as well.
        for records in (streams.odometry, streams.odometry_index, streams.sent_ns):
            del records[154]
        return start, streams

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    monkeypatch.setattr(measure_scenes, 'play', lossy_play)
    result = measure_scenes.measure(tmp_path / 'run', 'cut_in')
    assert not result['passed']
    assert result['odometry'] < COUNT and result['actors'] < COUNT
