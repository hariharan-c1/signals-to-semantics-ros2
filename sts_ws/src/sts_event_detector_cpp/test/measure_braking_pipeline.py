# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Run the M2.3D frozen paced and burst measurement protocol locally."""

import json
import math
import os
from pathlib import Path
from statistics import median
import subprocess
import tempfile
import time

from test_braking_acceptance import (
    accepted_stamps, compare_events, LABELS, motion, oracle)
from test_event_detector_node_integration import MS, running_probe, stamp_ns


def summary(values):
    """Return descriptive timings in ms with nearest-rank p95."""
    if not values:
        return {'n': 0}
    ordered = sorted(values)
    return {'n': len(values), 'median': round(median(ordered), 3),
            'p95': round(ordered[math.ceil(.95 * len(ordered)) - 1], 3),
            'max': round(ordered[-1], 3)}


def score(intervals):
    """Score physical coverage and one-to-one IoU matches on the frozen labels."""
    pairs = []
    covered = set()
    for i, (start, end) in enumerate(intervals):
        for j, (left, right) in enumerate(LABELS):
            overlap = max(0, min(end, right) - max(start, left))
            if overlap:
                covered.add(j)
                iou = overlap / (max(end, right) - min(start, left))
                if iou >= .5:
                    pairs.append((-iou, i, j))
    selected, labels, errors = set(), set(), []
    for _, i, j in sorted(pairs):
        if i not in selected and j not in labels:
            selected.add(i)
            labels.add(j)
            errors.append([abs(intervals[i][0] - LABELS[j][0]) / MS,
                           abs(intervals[i][1] - LABELS[j][1]) / MS])
    return {'covered': len(covered), 'labels': len(LABELS), 'iou_matches': len(labels),
            'false_positives': len(intervals) - len(selected),
            'matched_absolute_start_end_ms': errors}


def rss_kib(pids):
    """Sample resident size for the two node processes in KiB."""
    output = subprocess.check_output(['ps', '-o', 'pid=,rss=', '-p', ','.join(map(str, pids))],
                                     text=True)
    values = dict(tuple(map(int, line.split())) for line in output.splitlines())
    return [values[pid] for pid in pids]


def run(rate, directory, debug=True, burst=1):
    """Pace a fresh two-node drive and measure actual callback observation times."""
    samples = motion([1000 // rate])
    reference, _ = oracle(samples)
    sent = dict(samples)
    with running_probe(directory, two_nodes=True, debug=debug) as probe:
        rss_start = rss_kib(probe.process_ids)
        start = time.monotonic_ns() + 100 * MS
        slip = []
        for offset in range(0, len(samples), burst):
            planned = start + samples[offset][0]
            remaining = planned - time.monotonic_ns()
            while remaining > 0:
                probe.executor.spin_once(timeout_sec=min(remaining / 1e9, .01))
                remaining = planned - time.monotonic_ns()
            for timestamp, velocity in samples[offset:offset + burst]:
                probe.publish(timestamp, velocity)
                slip.append((probe.sent_at[timestamp] - planned) / MS)
        probe.settle(1.0)
        rss_end = rss_kib(probe.process_ids)
        # Leave out the start-up check, which sends a sample that must be rejected.
        log = probe.log.read_text()[probe.log_start:]
        ego = [stamp_ns(message.header.stamp) for message in probe.ego]
        accepted = accepted_stamps(log) if debug else None
        # The ego monitor and detector have separate subscriptions. Its
        # observed stamps are only a proxy when detector instrumentation is off.
        used = accepted if debug else ego
        ordered = (used == sorted(set(used)) and all(stamp in sent for stamp in used))
        observed_values = all(message.velocity_valid and
                              message.longitudinal_velocity_mps == sent.get(stamp)
                              for stamp, message in zip(ego, probe.ego))
        match = False
        actual_core = []
        telemetry = {}
        if ordered:
            delivered = [(stamp, sent[stamp]) for stamp in used]
            actual_core, telemetry = oracle(delivered)
            try:
                compare_events(probe.events, actual_core, delivered)
                match = True
            except AssertionError:
                pass
        send_times = list(probe.sent_at.values())
        event_stamps = [stamp_ns(event.header.stamp) for event in probe.events]
        event_latency = [(received - probe.sent_at[stamp]) / MS
                         for stamp, received in zip(event_stamps, probe.events_received_at)
                         if stamp in probe.sent_at]
        ego_latency = [(received - probe.sent_at[stamp]) / MS
                       for stamp, received in zip(ego, probe.ego_received_at)
                       if stamp in probe.sent_at]
        delays = [(stamp_ns(event.header.stamp) - stamp_ns(event.end_time)) / MS
                  for event in probe.events]
        gaps = log.count('Reset braking detector: source sample gap')
        rejections = log.count('Rejected ego state:')
        capacity = log.count('Braking detector evidence capacity loss')
        reference_match = False
        try:
            compare_events(probe.events, reference, samples)
            reference_match = True
        except AssertionError:
            pass
        event_intervals = [(stamp_ns(e.start_time), stamp_ns(e.end_time)) for e in probe.events]
        reference_intervals = [(int(r[1]), int(r[2])) for r in reference]
        measurements = {
            'rate_hz': rate, 'burst_size': burst, 'debug': debug,
            'sent': len(samples), 'ego_observed': len(ego),
            'detector_accepted': len(accepted) if debug else None,
            'source_missing_at_ego_monitor': len(set(sent) - set(ego)),
            'source_missing_at_detector': len(set(sent) - set(used)) if debug else None,
            'detector_only_stamps': len(set(used) - set(ego)) if debug else None,
            'ego_only_stamps': len(set(ego) - set(used)) if debug else None,
            'accepted_order_verified': ordered if debug else None,
            'ego_order_verified': ego == sorted(set(ego)),
            'ego_velocity_values_exact': observed_values,
            'expected_full_events': len(reference), 'expected_delivered_events': len(actual_core),
            'actual_events': len(probe.events), 'full_oracle_agreement': reference_match,
            'delivered_oracle_agreement': match if debug else None,
            'ego_monitor_proxy_agreement': match if not debug else None,
            'event_intervals_ms': [[a / MS, b / MS] for a, b in event_intervals],
            'confirmation_stamps_ms': [t / MS for t in event_stamps],
            'score_full_oracle': score(reference_intervals),
            'score_actual': score(event_intervals),
            'source_confirmation_delay_ms': delays, 'closing_latency_ms': event_latency,
            'closing_latency_summary_ms': summary(event_latency),
            'ego_receive_latency_summary_ms': summary(ego_latency),
            'send_slip_ms': summary(slip),
            'achieved_rate_hz': round((len(send_times) - 1) * 1e9 /
                                      (send_times[-1] - send_times[0]), 3),
            'send_spacing_ms': summary([(b - a) / MS for a, b in
                                        zip(send_times, send_times[1:])]),
            'gaps_logged': gaps, 'rejections_logged': rejections,
            'discarded_active_logged': log.count('Discarded active braking candidate on gap'),
            'capacity_warnings': capacity, 'oracle_peak_buffered': telemetry.get('peak_buffered'),
            'rss_start_kib_ego_detector': rss_start, 'rss_end_kib_ego_detector': rss_end,
        }
        gate = (ego == list(sent) and accepted == list(sent) and observed_values
                and reference_match and match and gaps == rejections == capacity == 0
                and len(event_latency) == len(reference))
        return measurements, gate


def main():
    """Execute the fixed runs sequentially and enforce only the 20 Hz reference gates."""
    pooled = []
    gates = []
    trials = [(20, 1, True)] * 3 + [
        (50, 1, True), (100, 1, True), (500, 25, True), (20, 1, False)]
    with tempfile.TemporaryDirectory(prefix='sts-braking-measure-') as tmp:
        root = Path(tmp)
        for index, (rate, burst, debug) in enumerate(trials):
            directory = root / str(index)
            directory.mkdir()
            os.environ['ROS_LOG_DIR'] = str(directory)
            result, gate = run(rate, directory, debug, burst)
            result['run'] = index + 1
            if index < 3:
                gates.append(gate)
                pooled.extend(result['closing_latency_ms'])
                result['reference_delivery_gate'] = gate
            print(json.dumps(result, sort_keys=True), flush=True)
    latency = summary(pooled)
    ordered = sorted(pooled)
    passed = (all(gates) and ordered and ordered[math.ceil(.95 * len(ordered)) - 1] <= 100
              and ordered[-1] <= 250)
    print(json.dumps({'reference_latency_ms': latency, 'delivery_gates': gates,
                      'reference_passed': bool(passed)}), flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
