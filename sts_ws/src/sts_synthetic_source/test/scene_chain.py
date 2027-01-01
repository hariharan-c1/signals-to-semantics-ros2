# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Play scenes through the three installed M2 nodes and compare the answers."""

from contextlib import contextmanager
import os
import re
import subprocess
import time
from unittest.mock import patch

from m2_4a_verify import number
from measure_vehicle_chain import chain, MS
from scene_reference import COUNT, SCENES
from source_harness import assert_streams, start_ns, start_source, Streams, wait_for_exit
from sts_interfaces.msg import BrakeEvent, ScenarioWindow
from test_window_manager_node_integration import stamp_ns
import verify_vehicle_chain

LOSS = verify_vehicle_chain.loss


def play(node, executor, domain, directory, scene, odometry=True, overrides=None,
         during=lambda source: None):
    """Play one scene to its end, check what the source sent and return its start."""
    streams = Streams(node, odometry)
    source = start_source(domain, directory / f'{scene}.log', scene, overrides)
    try:
        wait_for_exit(executor, source, 40, lambda: during(source))
        assert source.process.returncode == 0, source.text()
        assert 'Finished scene samples=241' in source.text(), source.text()
        assert_streams(streams, scene, start_ns(source), odometry=odometry)
        return start_ns(source), streams
    finally:
        source.stop()
        streams.close()


@contextmanager
def live_chain(directory):
    """Start the M2 nodes with the source as the only sender of odometry."""
    with chain(directory) as probe:
        probe.node.destroy_publisher(probe.odom)
        yield probe


def record(node, executor, domain, directory, scene):
    """Record a scene without gaps. Repeat only when messages were lost on the way."""
    for _ in range(3):
        start, streams = play(node, executor, domain, directory, scene)
        if streams.complete():
            return start, streams
        print(f'{scene}: {len(streams.odometry)} and {len(streams.actors)} samples arrived')
    raise AssertionError('no complete recording in three attempts')


def relay(probe, streams, sent):
    """Hand on each recorded sample once all three nodes have confirmed the previous one."""
    for message in streams.odometry:
        stamp = stamp_ns(message.header.stamp)
        sent[stamp] = time.monotonic_ns()
        probe.odom.publish(message)
        token = f'ego state stamp_ns={stamp}\n'
        probe.until(lambda: all(token in child.text() for child in probe.children), 20)


def loss_per_scene(starts):
    """Count odometry losses for one source process at a time."""
    # A node compares each message with the previous one of the same sender. It can therefore
    # report a loss inside a scene, but not before the first or after the last message.
    def loss(sent, received, log, units):
        if units != 'odometry samples':
            return LOSS(sent, received, log, units)
        positions = {stamp: i for i, stamp in enumerate(sent)}
        indices = [positions[stamp] for stamp in received]
        assert indices == sorted(set(indices))
        jumps, leading, trailing = [], [], []
        for start in starts:
            first = positions[start]
            scene = [i - first for i in indices if first <= i < first + COUNT]
            assert scene, 'a whole scene is missing'
            jumps += [b - a - 1 for a, b in zip(scene, scene[1:]) if b > a + 1]
            leading.append(scene[0])
            trailing.append(COUNT - 1 - scene[-1])
        assert jumps == [int(n) for n in re.findall(rf'Lost (\d+) {units} in transport', log)]
        # The window starts 2.1 s after the scene, so an earlier loss cannot touch it.
        assert max(leading) <= 40, leading
        return {'received': len(indices), 'lost': sum(jumps), 'leading': leading,
                'trailing': trailing}
    return loss


def check(probe, directory, sent, speeds, starts=None):
    """Compare every node with the pure cores, fed with the samples that arrived."""
    def kinematics(stamps):
        result = subprocess.run(
            [os.environ['WINDOW_PROBE'], '--ego'], text=True, capture_output=True, check=True,
            input=''.join(f'{t} {speeds[t]!r}\n' for t in stamps))
        rows = [line.split() for line in result.stdout.splitlines()]
        return {int(t): (int(t), float(v), number(a), number(j)) for t, v, a, j in rows}

    data = {'sent': list(sent.items()), 'events': probe.event_times,
            'windows': probe.received_ns, 'finish': False}
    # The M2.4C check also requires that every loss was reported with its exact size.
    loss = loss_per_scene(starts) if starts else LOSS
    with patch.multiple(verify_vehicle_chain, kinematics=kinematics, loss=loss):
        return verify_vehicle_chain.verify(directory, data, probe.events, probe.windows)


def assert_answers(probe, runs):
    """Compare events and windows with the approved lesson, scene by scene."""
    braking = [start for scene, start in runs if SCENES[scene][0]]
    assert len(probe.events) == len(probe.windows) == len(braking)
    for index, (event, window, start) in enumerate(zip(probe.events, probe.windows, braking), 1):
        def relative(*stamps):
            return [stamp_ns(stamp) - start for stamp in stamps]

        assert (event.event_id, window.window_id) == (index, index)
        assert relative(event.start_time, event.end_time, event.header.stamp) == [
            4100 * MS, 5700 * MS, 5950 * MS]
        assert event.drop_evidence == BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD
        assert abs(event.velocity_drop_mps - 4.) < 1e-9
        assert relative(window.requested_start_time, window.requested_end_time,
                        window.header.stamp) == [2100 * MS, 7700 * MS, 7700 * MS]
        assert window.closure == ScenarioWindow.CLOSURE_READY and window.complete
        assert window.event == event
        assert len(window.ego_states) == 113
