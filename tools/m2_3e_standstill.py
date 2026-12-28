#!/usr/bin/env python3
"""Paired signed-velocity replication under the frozen M2.3E protocol."""

import math
import subprocess
from collections import Counter
from random import Random
from statistics import median

from m2_3b_verify import DEFAULT_PROBE, fresh_drives, original_drives


SECOND = 1_000_000_000
TOLERANCES = (0., .05, .10, .20)


def encode(drives):
    """Serialize a batch once and send identical strings to every paired detector."""
    return ''.join(f'{index} {len(samples)}\n' +
                   ''.join(f'{t} {v!r}\n' for t, v in samples)
                   for index, samples in enumerate(drives))


def trial(data, drives, tolerance):
    """Allow only input-domain rejections and require per-drive accounting."""
    proc = subprocess.run([DEFAULT_PROBE, '--trial-tolerance', str(tolerance)],
                          input=data, text=True, capture_output=True, check=True)
    records = [[] for _ in drives]
    for line in proc.stdout.splitlines():
        fields = line.split()
        assert len(fields) == 15
        records[int(fields[0])].append(fields[1:])
    stats = proc.stderr.splitlines()
    assert len(stats) == len(drives)
    for i, (line, events) in enumerate(zip(stats, records)):
        index, accepted, rejected, emitted, gaps, discarded, short = map(int, line.split())
        assert index == i and accepted + rejected == len(drives[i]) and emitted == len(events)
        assert [int(e[0]) for e in events] == list(range(1, emitted + 1))
        yield events, Counter(accepted=accepted, rejected=rejected, emitted=emitted,
                              gaps=gaps, discarded=discarded, short=short)


def regression():
    """Compare every original candidate field and enforce strict-mode exits."""
    fixtures = [*original_drives(), *fresh_drives()]
    drives = [d.samples for d in fixtures]
    data = encode(drives)
    old = list(trial(data, drives, 0.))
    new = list(trial(data, drives, .1))
    assert len(old) == len(new) == 324
    for (before, left), (after, right) in zip(old, new):
        assert left == right and left['rejected'] == 0
        assert len(before) == len(after)
        for a, b in zip(before, after):
            assert a[:4] == b[:4] and a[-1] == b[-1]
            for x, y in zip(a[4:-1], b[4:-1]):
                assert (x == y == 'NA') or math.isclose(
                    float(x), float(y), abs_tol=1e-9, rel_tol=0)
    print('strict/development parity', len(drives), 'drives',
          sum(len(x) for x, _ in old), 'events')
    boundary = [[(0, 0.), (1, math.nextafter(-.10, -1.)), (2, 0.)]]
    invalid = encode(boundary)
    assert subprocess.run([DEFAULT_PROBE], input=invalid, text=True).returncode == 1
    assert subprocess.run([DEFAULT_PROBE], input='0 1\n0 bad\n', text=True).returncode == 2
    for tolerance in TOLERANCES:
        assert list(trial(invalid, boundary, tolerance))[0][1]['accepted'] == (
            3 if tolerance > .1 else 2)

    short = [d for d in fixtures if d.profile == 'short']
    for tolerance, results in [(0., old), (.1, new)]:
        errors = []
        for drive, (events, _) in zip(fixtures, results):
            if drive.profile != 'short' or not events:
                continue
            start, end, confirmed = map(int, events[0][1:4])
            target = drive.targets[0]
            assert max(start, target.start) < min(end, target.end)
            errors.append(((start - target.start) / 1e6, (end - target.end) / 1e6,
                           (confirmed - end) / 1e6))
        print('short', tolerance, len(errors), 'of', len(short), 'timing ms',
              [(min(v), median(v), max(v)) for v in zip(*errors)])


def clean_stops():
    """Compare rollback and development on the four independent reference rests."""
    for rest in (0., -.000001, -.01, -.10):
        samples = [(i * 50_000_000, rest if i >= 70 else 10. + (rest - 10.) * max(i - 20, 0) / 50.)
                   for i in range(101)]
        data = encode([samples])
        for tolerance in (0., .1):
            events, stats = next(trial(data, [samples], tolerance))
            assert len(events) == int(rest >= -tolerance)
            if events:
                fields = events[0]
                assert list(map(int, fields[1:4])) == [1050000000, 3700000000, 3950000000]
                assert float(fields[5]) == float(fields[11]) == rest
                assert math.isclose(float(fields[12]), 10. - rest, abs_tol=1e-9, rel_tol=0)
            print('clean', rest, tolerance, dict(stats), events)


def generate(rate, seed, strength, offset):
    """Return one signed trace and the physical braking interval in source nanoseconds."""
    rng = Random(seed)
    stop = 1 + 10 / strength if strength else 0
    count = math.ceil((stop + 3) * rate) if strength else 60 * rate
    samples = []
    for i in range(count + 1):
        speed = max(0., 10. - strength * max(0., i / rate - 1)) if strength else 0.
        samples.append((i * (SECOND // rate), speed + offset + rng.uniform(-.08, .08)))
    return samples, round(stop * SECOND)


def evaluate(events, end):
    """One physical label, positive overlap and at most one localized match."""
    result = Counter(trials=1)
    if not end:
        result['parked_fp'] = len(events)
        return result, None
    best_iou = 0.
    timing = None
    for event in events:
        start, finish, confirm = map(int, event[1:4])
        overlap = max(0, min(finish, end) - max(start, SECOND))
        ratio = overlap / (max(finish, end) - min(start, SECOND))
        if ratio > best_iou:
            best_iou = ratio
            timing = ((start - SECOND) / 1e6, (finish - end) / 1e6, (confirm - finish) / 1e6)
    result['covered'] = int(best_iou > 0)
    result['missed'] = 1 - result['covered']
    result['extras'] = len(events) - result['covered']
    result['localized'] = int(best_iou >= .5)
    result['iou_fp'] = len(events) - result['localized']
    return result, timing


def cells():
    """Enumerate immutable stop and one-minute parked trial cells."""
    for r, rate in enumerate((20, 50, 100)):
        for a, strength in enumerate((2, 4, 6)):
            for o, offset in enumerate((0., -.01, -.03)):
                yield rate, strength, offset, 2300000 + 10000*r + 1000*a + 200*o, 200
    for r, rate in enumerate((20, 100)):
        yield rate, 0, 0., 2400000 + 1000*r, 100


def main():
    """Run the actual pure detector and report paired outcomes and worst cells."""
    regression()
    clean_stops()
    totals = Counter()
    timings = {t: [] for t in TOLERANCES}
    for rate, strength, offset, seed, count in cells():
        counts = {t: Counter() for t in TOLERANCES}
        for first in range(0, count, 25):
            batch = [generate(rate, seed + i, strength, offset) for i in range(first, first + 25)]
            drives = [samples for samples, _ in batch]
            data = encode(drives)
            for tolerance in TOLERANCES:
                outcomes = trial(data, drives, tolerance)
                for i, (events, stats) in enumerate(outcomes):
                    scores, timing = evaluate(events, batch[i][1])
                    assert stats['rejected'] == sum(v < -tolerance for _, v in drives[i])
                    if strength and scores['missed'] and stats['discarded']:
                        scores['miss_with_discard'] += 1
                    counts[tolerance].update(stats)
                    counts[tolerance].update(scores)
                    if timing:
                        timings[tolerance].append(timing)
                    if (events and not strength) or (scores['missed'] and tolerance == .10):
                        print('investigate', tolerance, seed + first + i, stats, events)
        for tolerance, counters in counts.items():
            totals[tolerance, rate, strength, offset] = counters
            print('cell', tolerance, rate, strength, offset, dict(counters))
    for tolerance in TOLERANCES:
        selected = [(key, c) for key, c in totals.items() if key[0] == tolerance]
        braking = [(k, c) for k, c in selected if k[2]]
        print('stops', tolerance, dict(sum((c for k, c in braking), Counter())))
        print('worst', tolerance, min(braking, key=lambda x: x[1]['covered']))
        for rate in (20, 50, 100):
            print('rate', tolerance, rate, dict(sum((c for k, c in braking if k[1] == rate),
                                                    Counter())))
        for key, c in selected:
            if not key[2]:
                print('parked', tolerance, key[1], dict(c))
        print('timing ms min/median/max', tolerance,
              [(min(v), median(v), max(v)) for v in zip(*timings[tolerance])])


if __name__ == '__main__':
    main()
