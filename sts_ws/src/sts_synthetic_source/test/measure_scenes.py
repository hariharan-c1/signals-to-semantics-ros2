# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Measure every scene three times on fresh graphs outside the checkout."""

import argparse
import json
import os
from pathlib import Path
import time

from scene_chain import assert_answers, check, live_chain, play
from scene_reference import COUNT, PERIOD_NS, SCENES
from source_harness import scene_settings
from sts_synthetic_source.scene import Scene


def lossless(streams, result):
    """Require every sample at the three nodes and at both recorders, without a warning."""
    received = [link['received'] for link in result['links']]
    return received == [COUNT] * 3 and streams.complete() and result['warnings'] == 0


def measure(directory, scene):
    """Run one direct drive in real time and return its observations."""
    directory.mkdir(parents=True)
    os.environ['ROS_LOG_DIR'] = str(directory)
    with live_chain(directory) as probe:
        start, streams = play(probe.node, probe.executor, probe.domain, directory, scene)
        probe.settle(2.)
        # Our own recorder can lose samples too. The planned time and the scene itself then
        # stand in for them, so that an incomplete run is reported instead of crashing.
        motion = Scene(**scene_settings(scene))
        offsets = [index * PERIOD_NS for index in range(COUNT)]
        to_monotonic = time.monotonic_ns() - time.time_ns()
        sent = {start + offset: start + offset + to_monotonic for offset in offsets}
        sent.update(streams.sent_monotonic())
        speeds = {start + offset: motion.ego(offset / 1e9).speed_mps for offset in offsets}
        result = check(probe, directory, sent, speeds)
        steps = [(b - a) / 1e6 for a, b in zip(streams.sent_ns, streams.sent_ns[1:])]
        passed = lossless(streams, result)
        if passed:
            assert_answers(probe, [(scene, start)])
        return {'run': directory.name, 'passed': passed, 'odometry': len(streams.odometry),
                'actors': len(streams.actors),
                'received': [link['received'] for link in result['links']],
                'events': result['events'], 'windows': result['complete'],
                'window_ms': result['window_ms'], 'steps_ms': steps}


def main():
    """Run the nine approved drives once and report every one of them."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    directory = parser.parse_args().directory
    results = []
    for attempt in range(3):
        for scene in SCENES:
            result = measure(directory / f'{scene}-{attempt + 1}', scene)
            results.append(result)
            steps = result['steps_ms']
            print(json.dumps({**result, 'steps_ms': [min(steps), max(steps)]}), flush=True)
    delays = [delay for result in results for delay in result['window_ms']]
    steps = [step for result in results for step in result['steps_ms']]
    print(json.dumps({'windows': len(delays), 'max_window_ms': max(delays), 'steps': len(steps),
                      'step_ms': [min(steps), sum(steps) / len(steps), max(steps)]}))
    assert all(result['passed'] for result in results)
    assert len(delays) == 6 and max(delays) <= 250


if __name__ == '__main__':
    main()
