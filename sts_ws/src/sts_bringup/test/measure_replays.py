# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Measure live runs and their replays outside the checkout."""

import argparse
import json
from pathlib import Path
import time

from launch_runner import compare, replay, scene
from run_checks import assert_nodes, assert_recording
from scene_reference import SCENES


def measure(directory, name, run, *arguments, live=None):
    """Run one command, check it completely and report duration and size."""
    begin = time.monotonic()
    result = run(directory / name, *arguments, 'output:=recording', 'log_level:=debug')
    seconds = time.monotonic() - begin
    recording = directory / name / 'recording'
    report = {'run': name, 'exit': result.code, 'seconds': round(seconds, 1)}
    if result.code == 0:
        report['kilobytes'] = sum(f.stat().st_size for f in recording.iterdir()) // 1000
        try:
            expected = assert_recording(recording, name.split('-')[0])
            assert_nodes(result, expected)
            report['complete'] = True
        except AssertionError as error:
            report['complete'], report['problem'] = False, str(error)[:300]
        if live:
            comparison = compare(str(live), str(recording))
            report['equal'] = comparison.returncode == 0
            if not report['equal']:
                report['difference'] = comparison.stdout
    print(json.dumps(report), flush=True)
    return report


def main():
    """Run the approved plan once and report every command."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    directory = parser.parse_args().directory.resolve()
    required = []
    for name in SCENES:
        required.append(measure(directory, f'{name}-live', scene, name))
        live = directory / f'{name}-live' / 'recording'
        for attempt in (1, 2, 3):
            required.append(measure(directory, f'{name}-replay{attempt}', replay, live, live=live))
    live = directory / 'cut_in-live' / 'recording'
    for rate in (1, 5, 20):
        report = measure(directory, f'cut_in-rate{rate}', replay, live, f'rate:={rate}.0',
                         live=live)
        # The approved limit covers normal and five times the speed.
        if rate <= 5:
            required.append(report)
    assert all(r['exit'] == 0 and r['complete'] and r.get('equal', True) for r in required)


if __name__ == '__main__':
    main()
