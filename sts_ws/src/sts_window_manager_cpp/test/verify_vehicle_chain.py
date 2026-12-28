# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Replay the three installed consumers' actual input against the pure C++ cores."""

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import re
import subprocess

from m2_3b_verify import DEFAULT_PROBE, run_probe
from m2_4a_verify import Config, number
from measure_vehicle_chain import MS, speed
from rclpy.serialization import deserialize_message
from sts_interfaces.msg import BrakeEvent, ScenarioWindow
from test_window_manager_node_integration import assert_windows, core_windows, stamp_ns


def read_trace(log, expression):
    """Read one ordered stream of process acknowledgements."""
    return [int(value) for value in re.findall(expression + r' stamp_ns=(-?\d+)\n', log)]


def loss(sent, received, log, units):
    """Independently count skips using positions in the actual upstream sequence."""
    positions = {t: i for i, t in enumerate(sent)}
    assert received and len(positions) == len(sent)
    indices = [positions[t] for t in received]
    assert indices == sorted(set(indices))
    jumps = [b - a - 1 for a, b in zip(indices, indices[1:]) if b > a + 1]
    warnings = [int(n) for n in re.findall(r'Lost (\d+) ' + units + ' in transport', log)]
    assert jumps == warnings, (units, jumps[:20], warnings[:20], sum(jumps), sum(warnings))
    return {'received': len(received), 'lost': sum(jumps), 'reports': len(warnings),
            'leading': indices[0], 'trailing': len(sent) - indices[-1] - 1}


def kinematics(stamps):
    """Reconstruct the estimator using the actual delivered odometry timestamps."""
    data = ''.join(f'{t} {speed(t // MS)!r}\n' for t in stamps)
    result = subprocess.run([os.environ['WINDOW_PROBE'], '--ego'], input=data, text=True,
                            capture_output=True, check=True)
    records = {}
    for line in result.stdout.splitlines():
        t, velocity, acceleration, jerk = line.split()
        records[int(t)] = (int(t), float(velocity), number(acceleration), number(jerk))
    assert list(records) == stamps
    return records


def verify_events(events, samples):
    """Require each detected interval and all its raw and conditioned evidence."""
    records = run_probe(DEFAULT_PROBE, [samples])[0]
    assert len(records) == len(events), (len(records), len(events))
    gaps = {b for (a, _), (b, _) in zip(samples, samples[1:]) if b - a > 250 * MS}
    evidence = {
        'pass': BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD, 'below': BrakeEvent.DROP_BELOW_THRESHOLD,
        'unavailable': BrakeEvent.DROP_UNAVAILABLE}
    for actual, record in zip(events, records):
        times = (stamp_ns(actual.start_time), stamp_ns(actual.end_time),
                 stamp_ns(actual.header.stamp))
        assert times == tuple(record.event)
        assert actual.header.frame_id == 'base_link' and actual.event_id == record.number
        assert actual.drop_evidence == evidence[record.evidence]
        assert actual.closed_on_input_gap == (times[2] in gaps)
        assert actual.velocity_evidence_window_ns == 200 * MS
        assert actual.velocity_drop_threshold_mps == .8
        values = (actual.start_velocity_mps, actual.end_velocity_mps,
                  actual.start_ema_velocity_mps,
                  actual.end_ema_velocity_mps, actual.min_acceleration_mps2, actual.min_jerk_mps3,
                  actual.pre_median_velocity_mps, actual.post_median_velocity_mps,
                  actual.velocity_drop_mps)
        assert len(values) == len(record.signals)
        assert (actual.min_jerk_valid, actual.pre_median_valid, actual.post_median_valid) == tuple(
            v is not None for v in record.signals[5:8])
        for received, expected in zip(values, record.signals):
            assert math.isclose(received, expected or 0., rel_tol=0, abs_tol=1e-9)


def verify(directory, data, events, windows):
    """Check all four links, replay per-callback order and return bounded results."""
    sent = dict(data['sent'])
    origin = (directory / 'ego_state.log').read_text()
    detector = (directory / 'event_detector.log').read_text()
    manager = (directory / 'window.log').read_text()
    published = read_trace(origin, 'Published ego state')
    used = read_trace(detector, 'Accepted ego state')
    retained = read_trace(manager, 'Accepted ego state')
    links = [loss(sent, published, origin, 'odometry samples'),
             loss(published, used, detector, 'ego states'),
             loss(published, retained, manager, 'ego states')]
    event_map = {stamp_ns(e.header.stamp): e for e in events}
    closures = read_trace(manager, 'Accepted braking event')
    assert list(event_map) == closures and len(events) == len(closures)
    states = kinematics(published)
    verify_events(events, [(t, states[t][1]) for t in used])
    calls = []
    callbacks = re.findall(r'Accepted (ego state|braking event) stamp_ns=(-?\d+)\n', manager)
    for kind, token in callbacks:
        t = int(token)
        if kind == 'ego state':
            calls.append(('s', *states[t]))
        else:
            event = event_map[t]
            calls.append(('e', event.event_id, stamp_ns(event.start_time),
                          stamp_ns(event.end_time), t))
    if data['finish']:
        calls.append(('f',))
    expected = core_windows(Config(), calls)
    assert_windows(windows, expected, event_map, 250 * MS)
    warnings = [line.split(']: ')[-1] for log in (origin, detector, manager)
                for line in log.splitlines() if re.search(r'\[(WARN|ERROR|FATAL)\]', line)]
    assert len(windows) == len(data['windows']) and len(events) == len(data['events'])
    event_ms = [(rx - sent[stamp_ns(e.header.stamp)]) / MS
                for rx, e in zip(data['events'], events)]
    window_ms = [(rx - sent[stamp_ns(w.header.stamp)]) / MS
                 for rx, w in zip(data['windows'], windows)
                 if w.closure == ScenarioWindow.CLOSURE_READY]
    assert all(value >= 0 for value in event_ms + window_ms)
    return {
        'sent': len(sent), 'links': links, 'events': len(events), 'windows': len(windows),
        'complete': sum(w.complete for w in windows), 'warnings': len(warnings),
        'warning_examples': list(Counter(warnings))[:4],
        'samples': [len(w.ego_states) for w in windows],
        'event_ms': event_ms, 'window_ms': window_ms,
        'rss': [data.get('rss_before'), data.get('rss_after')]}


def read_run(directory):
    """Load an external synthetic capture for deterministic offline verification."""
    data = json.loads((directory / 'run.json').read_text())

    def decode(kind, cls):
        count = len(data[kind + 's'])
        return [deserialize_message(
            (directory / f'{kind}-{i}.cdr').read_bytes(), cls) for i in range(count)]

    return verify(directory, data, decode('event', BrakeEvent), decode('window', ScenarioWindow))


def main():
    """Evaluate every frozen run including any gate failure."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    delays = []
    passed = True
    runs = [f'{suite}-{i+1}' for suite, count in (
        ('endurance', 1), ('reference', 7), ('stress', 3)) for i in range(count)]
    for name in runs:
        result = read_run(args.directory / name)
        if name.startswith('reference-'):
            delays.extend(result['window_ms'])
            passed &= (result['sent'] == 261 and result['complete'] == result['windows'] == 3
                       and result['events'] == 3 and result['warnings'] == 0
                       and all(link['received'] == 261 for link in result['links']))
        for field in ('event_ms', 'window_ms'):
            timings = sorted(result[field])
            if len(timings) > 3:
                result[field] = {
                    'count': len(timings), 'p95': timings[math.ceil(.95 * len(timings)) - 1],
                    'maximum': max(timings)}
        result['samples'] = dict(Counter(result['samples']))
        print(name, json.dumps(result), flush=True)
    assert passed and len(delays) == 21
    ordered = sorted(delays)
    p95 = ordered[math.ceil(.95 * len(ordered)) - 1]
    print('Pooled windows', len(delays), 'p95', p95, 'max', max(delays))
    assert p95 <= 100 and max(delays) <= 250


if __name__ == '__main__':
    main()
