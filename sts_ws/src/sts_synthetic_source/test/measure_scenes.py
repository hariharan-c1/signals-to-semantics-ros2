# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Measure recorded scenes and deliberate pauses on fresh graphs outside the checkout."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import time

from recording import recorded_stamps, recorder, TYPES
from scene_chain import assert_answers, check, live_chain, play
from scene_reference import COUNT, PERIOD_NS, SCENES
from source_harness import scene_settings, start_ns, wait_for
from sts_synthetic_source.scene import Scene
from test_window_manager_node_integration import stamp_ns

MS = 1_000_000
RECEIVERS = ('/vehicle/odometry ego_state', '/sts/ego/state event_detector',
             '/sts/ego/state window_manager', '/sts/events/braking window_manager',
             '/vehicle/odometry rosbag2_recorder', '/sts/actors/tracked rosbag2_recorder',
             '/vehicle/odometry window_probe', '/sts/actors/tracked window_probe')
# The order of the children in the M2.4C chain.
NODES = {'window': 0, 'detector': 1, 'ego': 2}
# The brake ends at 5.6 s and is confirmed at 5.95 s, so this pause covers both.
PAUSE_NS = (4500 * MS, 6500 * MS)
LIMIT_MS = 250
# A node paused for 2 s shows at least this gap between two samples.
SEEN_PAUSE_MS = 1900


class Pause:
    """Stop one node for a fixed part of the scene."""

    def __init__(self, child):
        """Remember the process and wait for the scene to start."""
        self.child, self.begin, self.ends_ns = child, None, None

    def __call__(self, source):
        """Act once at each end of the pause."""
        if self.child is None or self.ends_ns:
            return
        if self.begin is None:
            if 'Started scene' not in source.text():
                return
            self.begin = start_ns(source)
            self.stopped = False
        now = time.time_ns() - self.begin
        if not self.stopped and now >= PAUSE_NS[0]:
            self.child.process.send_signal(signal.SIGSTOP)
            self.stopped = True
        elif self.stopped and now >= PAUSE_NS[1]:
            self.ends_ns = time.time_ns()
            self.child.process.send_signal(signal.SIGCONT)


def arrivals(text):
    """Read when a node used each sample: log time and source stamp."""
    rows = re.findall(
        r'\[DEBUG\] \[(\d+)\.(\d{9})\].*?(?:Published|Accepted) ego state stamp_ns=(\d+)', text)
    return [(int(sec) * 1000 * MS + int(ns), int(stamp)) for sec, ns, stamp in rows]


def exact(start, streams, bag, used, result):
    """Require the expected stamps themselves everywhere, not only their number."""
    expected = [start + index * PERIOD_NS for index in range(COUNT)]
    return (streams.complete() and result['warnings'] == 0
            and all([stamp for _, stamp in samples] == expected for samples in used.values())
            and all(bag[topic] == expected for topic in TYPES))


def delay_ms(sent, received, pause_end=None):
    """Measure from the deciding sample, or from the end of a pause that held it up."""
    held = pause_end is not None and sent < pause_end <= received
    return (received - (pause_end if held else sent)) / MS


def pause_happened(result):
    """Require an observed interruption and a recovery time for each node when one is planned."""
    if result['paused'] is None:
        return not result['recovery_ms']
    return (result['longest_pause_ms'][result['paused']] >= SEEN_PAUSE_MS
            and len(result['recovery_ms']) == len(NODES))


def in_time(result):
    """Check the approved delays of events, windows and the recovery after a pause."""
    return max(result['event_ms'] + result['window_ms'] + result['recovery_ms'],
               default=0) <= LIMIT_MS


def measure(directory, scene, paused=None):
    """Run one recorded drive in real time and return its observations."""
    directory.mkdir(parents=True)
    os.environ['ROS_LOG_DIR'] = str(directory)
    with live_chain(directory) as probe:
        pause = Pause(probe.children[NODES[paused]] if paused else None)
        with recorder(probe.domain, directory):
            start, streams = play(probe.node, probe.executor, probe.domain, directory, scene,
                                  overrides=wait_for(*RECEIVERS), during=pause)
            probe.settle(1.)
        # Our own recorder can lose samples too. The planned time and the scene itself then
        # stand in for them, so that an incomplete run is reported instead of crashing.
        motion = Scene(**scene_settings(scene))
        offsets = [index * PERIOD_NS for index in range(COUNT)]
        to_wall = time.time_ns() - time.monotonic_ns()
        sent = {start + offset: start + offset - to_wall for offset in offsets}
        sent.update(streams.sent_monotonic())
        speeds = {start + offset: motion.ego(offset / 1e9).speed_mps for offset in offsets}
        result = check(probe, directory, sent, speeds)
        used = {name: arrivals(probe.children[index].text()) for name, index in NODES.items()}
        bag = recorded_stamps(directory)
        complete = exact(start, streams, bag, used, result)
        if complete:
            assert_answers(probe, [(scene, start)])

        def delays(times, messages):
            """Measure each message on the monotonic clock."""
            pause_end = pause.ends_ns - to_wall if pause.ends_ns else None
            return [delay_ms(sent[stamp_ns(m.header.stamp)], now, pause_end)
                    for now, m in zip(times, messages)]

        recovery = []
        if pause.ends_ns:
            for samples in used.values():
                fresh = [now for now, stamp in samples
                         if now >= pause.ends_ns and now - stamp < PERIOD_NS]
                recovery.append((min(fresh) - pause.ends_ns) / MS if fresh else float('inf'))
        steps = [(b - a) / MS for a, b in zip(streams.sent_ns, streams.sent_ns[1:])]
        observed = {
            'run': directory.name, 'paused': paused, 'complete': complete,
            'received': {name: len(samples) for name, samples in used.items()},
            'recorded': [len(bag[topic]) for topic in TYPES],
            'odometry': len(streams.odometry), 'actors': len(streams.actors),
            'events': result['events'], 'windows': result['complete'],
            'samples': result['samples'],
            'event_ms': delays(probe.event_times, probe.events),
            'window_ms': delays(probe.received_ns, probe.windows), 'recovery_ms': recovery,
            'raw_event_ms': result['event_ms'],
            'oldest_ms': {name: max(now - stamp for now, stamp in samples) / MS
                          for name, samples in used.items()},
            'longest_pause_ms': {
                name: max(b - a for (a, _), (b, _) in zip(samples, samples[1:])) / MS
                for name, samples in used.items()},
            'steps_ms': [min(steps), max(steps)]}
        observed['passed'] = complete and pause_happened(observed) and in_time(observed)
        return observed


def main():
    """Run the approved drives once and report every one of them."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    directory = parser.parse_args().directory
    plan = [(f'{scene}-{attempt}', scene, None) for attempt in (1, 2, 3) for scene in SCENES]
    plan += [(f'pause-{name}', 'cut_in', name) for name in NODES]
    results = []
    for name, scene, paused in plan:
        results.append(measure(directory / name, scene, paused))
        print(json.dumps(results[-1]), flush=True)
    for name in ('event_ms', 'window_ms', 'recovery_ms'):
        print(name, 'max', max(value for result in results for value in result[name]))
    assert sum(result['events'] for result in results) == 9
    assert sum(len(result['recovery_ms']) for result in results) == len(NODES) ** 2
    assert all(result['passed'] for result in results)


if __name__ == '__main__':
    main()
