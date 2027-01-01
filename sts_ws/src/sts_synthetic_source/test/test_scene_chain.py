# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the approved answers of all scenes through the installed M2 nodes."""

import random
import signal
import time

from measure_vehicle_chain import chain
import pytest
from scene_chain import (
    assert_answers, check, live_chain, loss_per_scene, play, record, relay)
from scene_reference import COUNT, PERIOD_NS, SCENES
from source_harness import (
    listener, start_ns, start_source, Streams, wait_for, wait_for_exit)
from test_window_manager_node_integration import stamp_ns
from verify_vehicle_chain import read_trace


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
            # Without our own odometry recorder the source has to wait for the ego node.
            start, _ = play(
                probe.node, probe.executor, probe.domain, tmp_path, scene, odometry=False)
            runs.append((scene, start))
            to_monotonic = time.monotonic_ns() - time.time_ns()
            for index, message in enumerate(recording.odometry):
                stamp = start + index * PERIOD_NS
                sent[stamp] = stamp + to_monotonic
                known[stamp] = message.twist.twist.linear.x
        probe.settle(2.)
        result = check(probe, tmp_path, sent, known, [start for _, start in runs])
        print('Live links', result['links'])
        ego, detector, window = result['links']
        if not any((ego['lost'], *ego['trailing'], detector['lost'], window['lost'])):
            assert_answers(probe, runs)


@pytest.mark.parametrize('recorder_first', [False, True])
def test_source_waits_for_a_late_ego_node(tmp_path, recorder_first):
    """Hold the ego node back and require that the scene does not start without it."""
    with live_chain(tmp_path) as probe:
        ego = probe.children[2]
        ego.process.send_signal(signal.SIGSTOP)
        overrides = {'duration_s': 1.0}
        waiting = 'Waiting for a subscriber'
        if recorder_first:
            # Another listener would start the scene alone. The start list prevents that.
            Streams(probe.node)
            overrides.update(wait_for(
                '/vehicle/odometry ego_state', '/vehicle/odometry window_probe'))
            waiting = 'Waiting for /vehicle/odometry ego_state (not there)\n'
        source = start_source(probe.domain, tmp_path / 'source.log', 'cut_in', overrides)
        try:
            probe.settle(3.)
            assert waiting in source.text()
            assert 'Started scene' not in source.text()
            ego.process.send_signal(signal.SIGCONT)
            wait_for_exit(probe.executor, source, 20)
            assert source.process.returncode == 0
        finally:
            source.stop()
        # A few samples may still be lost on a busy computer, but not the whole start.
        first = read_trace(ego.text(), 'Published ego state')[0]
        assert first - start_ns(source) <= 5 * PERIOD_NS


SENT = [scene * 1000 + i for scene in range(2) for i in range(COUNT)]


@pytest.mark.parametrize('missing, log, leading', [
    ([], '', [0, 0]),
    (range(1000, 1019), '', [0, 19]),
    ([50, 51], 'Lost 2 odometry samples in transport', [0, 0])])
def test_loss_is_counted_per_scene(missing, log, leading):
    """Accept reported losses, and unreported ones only before a new sender's first message."""
    received = [stamp for stamp in SENT if stamp not in missing]
    result = loss_per_scene([0, 1000])(SENT, received, log, 'odometry samples')
    assert result['leading'] == leading and result['received'] == len(received)


@pytest.mark.parametrize('missing', [[50, 51], range(1000, 1041), range(1000, 1000 + COUNT)])
def test_silent_loss_fails(missing):
    """Refuse an unreported loss inside a scene, a long one at its start, or a lost scene."""
    received = [stamp for stamp in SENT if stamp not in missing]
    with pytest.raises(AssertionError):
        loss_per_scene([0, 1000])(SENT, received, '', 'odometry samples')
