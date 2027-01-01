# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the approved answers of all scenes through the installed M2 nodes."""

import random
import time

from measure_vehicle_chain import chain
import pytest
from scene_chain import assert_answers, check, live_chain, play, record, relay
from scene_reference import COUNT, PERIOD_NS, SCENES
from source_harness import listener
from test_window_manager_node_integration import stamp_ns


@pytest.fixture(autouse=True)
def ros_logs(tmp_path, monkeypatch):
    """Keep the logs inside the test directory."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))


@pytest.fixture(scope='module')
def recorded(tmp_path_factory):
    """Record each scene once from the installed source."""
    directory = tmp_path_factory.mktemp('recorded')
    domain = random.SystemRandom().randrange(1, 100)
    with listener(domain) as (node, executor):
        return {scene: record(node, executor, domain, directory, scene)
                for scene in SCENES}


def speeds(streams):
    """Map each stamp to the speed in the message."""
    return {stamp_ns(m.header.stamp): m.twist.twist.linear.x for m in streams.odometry}


@pytest.mark.parametrize('scene', SCENES)
def test_scene(tmp_path, recorded, scene):
    """Give the approved answer on a fresh graph, independent of computer speed."""
    start, streams = recorded[scene]
    with chain(tmp_path) as probe:
        sent = {}
        relay(probe, streams, sent)
        probe.settle(1.)
        result = check(probe, tmp_path, sent, speeds(streams))
        assert result['warnings'] == 0
        assert [link['received'] for link in result['links']] == [COUNT] * 3
        assert_answers(probe, [(scene, start)])


def test_scenes_without_restarting(tmp_path, recorded):
    """Play all scenes on one graph and compare the two braking scenes directly."""
    with chain(tmp_path) as probe:
        sent, known = {}, {}
        for _, streams in recorded.values():
            relay(probe, streams, sent)
            known.update(speeds(streams))
        probe.settle(1.)
        result = check(probe, tmp_path, sent, known)
        # Ego and detector report both pauses between scenes. The window node stays silent,
        # because only a pause inside a window concerns it.
        assert result['warnings'] == 4
        assert set(result['warning_examples']) == {
            'Reset ego derivative history: source sample gap',
            'Reset braking detector: source sample gap'}
        assert [link['received'] for link in result['links']] == [3 * COUNT] * 3
        assert_answers(probe, [(scene, start) for scene, (start, _) in recorded.items()])

    # The scenes may differ only in start time, IDs and rounding, but not in our own motion.
    def content(window, scene):
        start = recorded[scene][0]
        return [(stamp_ns(s.header.stamp) - start, s.longitudinal_velocity_mps,
                 s.longitudinal_acceleration_mps2, s.longitudinal_jerk_mps3)
                for s in window.ego_states]

    first, second = probe.windows
    for a, b in zip(content(first, 'cut_in'), content(second, 'braking_without_cut_in'),
                    strict=True):
        assert a == pytest.approx(b, rel=0, abs=1e-9)
    # Only the sideways position tells the cut-in from its control.
    sideways = {scene: [m.actors[0].position.y for m in streams.actors]
                for scene, (_, streams) in recorded.items()}
    assert sideways['cut_in'][-1] == pytest.approx(0, abs=1e-9)
    assert set(sideways['braking_without_cut_in']) == set(sideways['quiet_road']) == {3.5}


def test_live_connection(tmp_path, recorded):
    """Connect source and nodes directly. A busy computer may lose samples, but not silently."""
    with live_chain(tmp_path) as probe:
        runs, sent, known = [], {}, {}
        for scene, (_, recording) in recorded.items():
            start, _ = play(probe.node, probe.executor, probe.domain, tmp_path, scene)
            runs.append((scene, start))
            to_monotonic = time.monotonic_ns() - time.time_ns()
            for index, message in enumerate(recording.odometry):
                stamp = start + index * PERIOD_NS
                sent[stamp] = stamp + to_monotonic
                known[stamp] = message.twist.twist.linear.x
        probe.settle(2.)
        result = check(probe, tmp_path, sent, known)
        print('Live links', result['links'])
        if all(link['received'] == 3 * COUNT for link in result['links']):
            assert_answers(probe, runs)
