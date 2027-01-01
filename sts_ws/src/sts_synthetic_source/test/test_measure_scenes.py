# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check that the acceptance measurement cannot overlook a missing message."""

import measure_scenes
import pytest
from recording import TYPES
from scene_reference import COUNT, PERIOD_NS
from source_harness import Streams

START = 1_000
EXPECTED = [START + index * PERIOD_NS for index in range(COUNT)]
ODOMETRY, ACTORS = TYPES


def without(place, index):
    """Build a complete run, then take one sample away at one place."""
    def stamps(name):
        return [stamp for i, stamp in enumerate(EXPECTED) if (name, i) != (place, index)]

    streams = Streams.__new__(Streams)
    streams.odometry_index, streams.actor_index = (
        [i for i in range(COUNT) if (name, i) != (place, index)]
        for name in ('our odometry', 'our actors'))
    bag = {ODOMETRY: stamps('bag odometry'), ACTORS: stamps('bag actors')}
    used = {name: [(0, stamp) for stamp in stamps(name)] for name in measure_scenes.NODES}
    return START, streams, bag, used


def test_complete_run_passes():
    """Accept a run in which everything arrived."""
    assert measure_scenes.exact(*without(None, None), {'warnings': 0})


@pytest.mark.parametrize('index', [0, 80, COUNT - 1])
@pytest.mark.parametrize('place', [
    'our odometry', 'our actors', 'bag odometry', 'bag actors', 'ego', 'detector', 'window'])
def test_missing_sample_fails(place, index):
    """Refuse a run with one sample missing anywhere, also the first or the last."""
    assert not measure_scenes.exact(*without(place, index), {'warnings': 0})


def test_right_number_of_wrong_samples_fails():
    """Refuse the expected number of samples when one of them has another stamp."""
    start, streams, bag, used = without(None, None)
    bag[ACTORS][80] += 1
    assert not measure_scenes.exact(start, streams, bag, used, {'warnings': 0})


def test_warning_fails():
    """Refuse a run with an unexpected warning."""
    assert not measure_scenes.exact(*without(None, None), {'warnings': 1})


@pytest.mark.parametrize('late', ['event_ms', 'window_ms', 'recovery_ms'])
def test_late_result_fails(late):
    """Refuse a delay above the limit in each of the three times."""
    times = {'event_ms': [250.], 'window_ms': [10.], 'recovery_ms': []}
    assert measure_scenes.in_time(times)
    assert not measure_scenes.in_time({**times, late: [250.1]})


@pytest.mark.parametrize('paused, gap, recovery, accepted', [
    (None, 60., [], True), ('ego', 2040., [9., 9., 9.], True),
    ('ego', 60., [], False), ('ego', 60., [9., 9., 9.], False),
    ('ego', 2040., [], False), ('ego', 2040., [9., 9.], False)])
def test_planned_pause_must_be_seen(paused, gap, recovery, accepted):
    """Refuse a pause run in which the pause or a recovery time is missing."""
    gaps = {'ego': gap, 'detector': 2040., 'window': 2040.}
    assert measure_scenes.pause_happened(
        {'paused': paused, 'longest_pause_ms': gaps, 'recovery_ms': recovery}) == accepted


@pytest.mark.parametrize('sent, received, expected', [
    (100, 110, 10), (100, 510, 10), (100, 900, 400), (600, 610, 10)])
def test_delay_starts_at_the_pause_only_when_held(sent, received, expected):
    """Use the end of the pause at 500 ms only for results that had to wait for it."""
    ms = measure_scenes.MS
    assert measure_scenes.delay_ms(sent * ms, received * ms, 500 * ms) == expected
    assert measure_scenes.delay_ms(sent * ms, received * ms) == received - sent


def test_measured_run_reports_lost_messages(tmp_path, monkeypatch):
    """Drop one message of each stream from a real run and get a report, not a crash."""
    play = measure_scenes.play

    def lossy_play(*args, **options):
        start, streams = play(*args, **options)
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
