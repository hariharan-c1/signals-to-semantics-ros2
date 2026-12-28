# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Verify the complete installed M2 vehicle chain."""

import signal
import time

from measure_vehicle_chain import chain, MS, save, send
import pytest
from sts_interfaces.msg import ScenarioWindow
from verify_vehicle_chain import verify


@pytest.fixture(autouse=True)
def logs(tmp_path, monkeypatch):
    """Use a fresh log area for each graph."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))


def acknowledged(probe, sent, stamp):
    """Deliver one observation to all three consumers and bound their progress."""
    sent[stamp] = send(probe, stamp)
    token = f'ego state stamp_ns={stamp}\n'
    probe.until(lambda: all(token in node.text() for node in probe.children), 10)


def test_timing_invariance(tmp_path):
    """Replay the same drive on new graphs and compare every serialized result."""
    outputs = []
    for mode in ('lockstep', 'uneven'):
        directory = tmp_path / mode
        directory.mkdir()
        with chain(directory) as probe:
            sent = {}
            for i in range(261):
                acknowledged(probe, sent, i * 50 * MS)
                if mode == 'uneven':
                    probe.settle(.35 if i in (46, 60, 110, 142, 175) else .002 * (i % 4))
            data = save(directory, probe, sent)
            result = verify(directory, data, probe.events, probe.windows)
            assert result['warnings'] == 0
            assert all(link['received'] == 261 for link in result['links'])
            assert result['complete'] == result['windows'] == result['events'] == 3
            outputs.append((probe.events, probe.windows))
    assert outputs[0] == outputs[1]


def test_short_replay(tmp_path):
    """End after confirmation but before the last post boundary and verify the handshake."""
    with chain(tmp_path) as probe:
        sent = {}
        for i in range(172):
            acknowledged(probe, sent, i * 50 * MS)
        data = save(tmp_path, probe, sent, finish=True)
        result = verify(tmp_path, data, probe.events, probe.windows)
        assert result['windows'] == result['events'] == 3
        assert result['complete'] == 2
        assert probe.windows[-1].closure == ScenarioWindow.CLOSURE_END_OF_INPUT
        assert not probe.windows[-1].end_covered
        assert result['warnings'] == 0


@pytest.mark.parametrize('link,child_index', [(1, 2), (2, 1), (4, 0)])
def test_forced_loss(tmp_path, link, child_index):
    """Stop one reader and compare each logged jump against the real upstream stamps."""
    with chain(tmp_path) as probe:
        sent = {}
        for i in range(45):
            acknowledged(probe, sent, i * 50 * MS)
        child = probe.children[child_index]
        child.process.send_signal(signal.SIGSTOP)
        try:
            # Exceed the socket buffer while keeping the 200 ms evidence ring in range.
            for i in range(1, 20001):
                stamp = (2200 + i) * MS
                sent[stamp] = send(probe, stamp)
                if i % 25 == 0:
                    time.sleep(.001)
        finally:
            child.process.send_signal(signal.SIGCONT)
        probe.settle(1.0)
        # Return to 20 Hz and include a whole cycle after recovery.
        for i in range(445, 781):
            acknowledged(probe, sent, i * 50 * MS)
        data = save(tmp_path, probe, sent)
        result = verify(tmp_path, data, probe.events, probe.windows)
        print('Forced loss', link, result['links'], result['samples'], result['complete'])
        assert result['links'][{1: 0, 2: 1, 4: 2}[link]]['lost'] > 0
        assert result['windows'] >= 1
