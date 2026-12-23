#!/usr/bin/env python3
"""Compare the release C++ detector with the frozen M2.3A and M2.3B protocols."""

import argparse
from collections import Counter
from itertools import accumulate, cycle, groupby, islice
from math import isclose
from pathlib import Path
from random import Random
from statistics import mean, median
import subprocess
from typing import NamedTuple

import m2_3a_conditioning_pilot as pilot
import m2_3a_trigger_comparison as trigger
import m2_3a_velocity_reduction as reduction
from m2_3a_conditioning_pilot import MS, Event
from m2_3a_trigger_comparison import Interval


DEFAULT_PROBE = (Path(__file__).resolve().parents[1] /
                 "sts_ws/build/sts_event_detector_cpp/braking_probe")


class Drive(NamedTuple):
    profile: str
    key: str
    samples: list
    targets: list


class Record(NamedTuple):
    number: int
    event: Event
    signals: tuple
    evidence: str


def original_drives():
    profiles = {**trigger.PROFILES, reduction.CONTROL: ((2, 2.30, -2.5),)}
    for grid, noise, name, samples, targets in trigger.fixtures(profiles):
        stamp, speed = samples[-1]
        tail = [(stamp + i * pilot.STEP, speed) for i in range(1, 21)]
        yield Drive(name, f"{grid}/{noise}", samples + tail, targets)


def fresh_drives():
    # Frozen in M2_3B_BRAKING_CANDIDATES.md. Units are ms and m/s².
    profiles = (
        ("cruise", ()),
        ("mild", ((1730, 3910, -.70),)),
        ("near negative", ((2130, 2430, -2.6),)),
        ("short", ((1730, 2030, -2.9),)),
        ("near positive", ((2170, 2530, -2.3),)),
        ("sustained", ((1370, 2620, -2.4),)),
        ("interrupted", ((2110, 2580, -3.2), (2700, 3230, -3.2))),
        ("pair", ((1230, 1800, -3.4), (3170, 3880, -2.6))),
        ("sharp", ((3090, 3350, -4.0),)),
    )
    for row, (name, intervals) in enumerate(profiles):
        labels = []
        if name == "pair":
            labels = [Interval(start * MS, end * MS) for start, end, _ in intervals]
        elif name not in ("cruise", "mild", "near negative"):
            labels = [Interval(intervals[0][0] * MS, intervals[-1][1] * MS)]
        for grid, steps in enumerate(((40,), (32, 58, 42, 68))):
            stamps = list(accumulate(islice(cycle(steps), 200 if grid == 0 else 160), initial=0))
            assert stamps[-1] == 8000
            for replicate in range(10):
                seed = 23000 + 100 * row + 10 * grid + replicate
                rng = Random(seed)
                samples = []
                for stamp in stamps:
                    delta = sum(a * max(0, min(stamp, end) - start) / 1000
                                for start, end, a in intervals)
                    error = rng.uniform(-.08, .08) if replicate else 0
                    samples.append((stamp * MS, 18 + delta + error))
                yield Drive(name, f"{grid}/{replicate}", samples, labels)


def run_probe(probe, streams):
    lines = []
    results = [[] for _ in streams]
    for index, samples in enumerate(streams):
        lines.append(f"{index} {len(samples)}")
        lines.extend(f"{stamp} {velocity!r}" for stamp, velocity in samples)
    output = subprocess.run([probe], input="\n".join(lines) + "\n", text=True,
                            stdout=subprocess.PIPE, check=True).stdout
    for line in output.splitlines():
        fields = line.split()
        assert len(fields) == 15, line
        drive, number, start, end, confirmed = map(int, fields[:5])
        signals = tuple(None if v == "NA" else float(v) for v in fields[5:-1])
        results[drive].append(Record(number, Event(start, end, confirmed), signals, fields[-1]))
    return results


def reference(drive):
    samples = drive.samples
    raw = dict(samples)
    filtered = {p.stamp: p for p in pilot.condition(samples, "EMA")}
    candidates = reduction.measure(samples, "Assisted")
    for number, (event, drops) in enumerate(candidates, 1):
        start, end = event.start, event.end
        within = [p for t, p in filtered.items() if start <= t <= end]
        pre = [v for t, v in samples if start - reduction.WINDOW <= t < start]
        post = [v for t, v in samples if end < t <= end + reduction.WINDOW]
        values = (raw[start], raw[end], filtered[start].velocity, filtered[end].velocity,
                  min(p.acceleration for p in within if p.acceleration is not None),
                  min((p.jerk for p in within if p.jerk is not None), default=None),
                  median(pre) if pre else None, median(post) if post else None, drops["C"])
        evidence = "unavailable"
        if drops["C"] is not None:
            evidence = "pass" if drops["C"] >= pilot.MIN_DROP else "below"
        yield Record(number, event, values, evidence)


def verify(probe, drives):
    streams = [drive.samples for drive in drives]
    results = run_probe(probe, streams)
    assert run_probe(probe, streams) == results, "replay differed"
    prefixes = []
    expected_prefixes = []
    for drive, records in zip(drives, results):
        expected = list(reference(drive))
        context = (drive.profile, drive.key)
        assert len(expected) == len(records), (context, records, expected)
        for actual, ref in zip(records, expected):
            assert actual.number == ref.number and actual.event == ref.event, (context, actual, ref)
            assert actual.evidence == ref.evidence, (context, actual, ref)
            for value, target in zip(actual.signals, ref.signals):
                assert (value is None) == (target is None), (context, actual, ref)
                if value is not None:
                    assert isclose(value, target, rel_tol=0, abs_tol=1e-9), (context, actual, ref)
        cutoffs = {drive.samples[len(drive.samples) // 2][0]}
        for record in records:
            cutoffs.update((record.event.confirmed - 1, record.event.confirmed))
        for cutoff in sorted(cutoffs):
            prefixes.append([pair for pair in drive.samples if pair[0] <= cutoff])
            expected_prefixes.append([r for r in records if r.event.confirmed <= cutoff])
    assert run_probe(probe, prefixes) == expected_prefixes, "source prefix differed"
    print(f"{len(drives)} drives, {sum(map(len, results))} candidates, "
          f"{len(prefixes)} prefixes, exact replay and Python agreement")
    return results


def overlap(event, target):
    return min(event.end, target.end) > max(event.start, target.start)


def score(drives, results, strict, correction_ms=0):
    totals = Counter()
    control_fp = Counter()
    misses = Counter()
    timing = []
    for drive, records in zip(drives, results):
        events = []
        for record in records:
            if strict and record.evidence != "pass":
                continue
            e = record.event
            floor = drive.samples[0][0]  # Scored drives are continuous.
            events.append(Event(max(floor, e.start - correction_ms * MS),
                                max(floor, e.end - correction_ms * MS), e.confirmed))
        matches = pilot.match(events, drive.targets)
        totals["labels"] += len(drive.targets)
        totals["matches"] += len(matches)
        totals["fp"] += len(events) - len(matches)
        if not drive.targets:
            control_fp[drive.profile] += len(events)
        for target in drive.targets:
            covered = any(overlap(event, target) for event in events)
            totals["covered"] += covered
            if not any(t == target for _, t in matches):
                reason = "insufficient IoU" if covered else "no overlap"
                if not covered and strict and any(overlap(r.event, target) for r in records):
                    reason = "evidence excluded"
                misses[drive.profile, reason] += 1
        for event in events:
            if not any(e == event for e, _ in matches):
                totals["duplicates"] += bool(pilot.match([event], [t for _, t in matches]))
        for event, target in matches:
            timing.append((abs(event.start - target.start), abs(event.end - target.end),
                           event.confirmed - event.end, event.confirmed - target.end))
    mode = "strict" if strict else "retained"
    print(f"{mode}, correction {correction_ms} ms: {totals['covered']} covered, "
          f"{totals['matches']}/{totals['labels']} matches, {totals['fp']} FP, "
          f"{sum(misses.values())} misses, {totals['duplicates']} duplicates")
    print("  controls", dict(control_fp), "misses", dict(misses))
    print("  mean ms (absolute onset/end, confirmation from estimated/physical end)",
          [round(mean(c) / MS, 1) for c in zip(*timing)])
    return totals, control_fp


def check_baseline(drives, results):
    assert len(drives) == 144
    for strict, covered, matched, supplemental in ((True, 70, 65, 2), (False, 72, 67, 20)):
        totals, controls = score(drives, results, strict)
        assert totals["labels"] == 72
        assert (totals["covered"], totals["matches"]) == (covered, matched)
        assert controls["cruise"] == controls["mild"] == 0
        assert controls[reduction.CONTROL] == supplemental
        assert totals["fp"] == supplemental + 5 and not totals["duplicates"]


def diagnose_empty_drives(drives, results):
    """Reconstruct acceleration streaks independently for the missed positive drives."""
    for drive, records in zip(drives, results):
        if records or not drive.targets:
            continue
        points = list(pilot.condition(drive.samples, "EMA"))

        def braking(point):
            return point.acceleration is not None and point.acceleration <= pilot.ACC_LIMIT

        streaks = [list(group) for hit, group in groupby(points, braking) if hit]
        assert len(streaks) == 2, (drive.profile, drive.key, streaks)
        first, retry = streaks
        assert first[-1].stamp - first[0].stamp < trigger.SUSTAIN
        assert retry[-1].stamp - retry[0].stamp >= trigger.SUSTAIN
        # A failed tentative run consumes the old hint. Check for a fresh one.
        hints = [p for p in points if first[-1].stamp < p.stamp < retry[0].stamp
                 and retry[0].stamp - p.stamp <= trigger.HINT_LIMIT
                 and p.jerk is not None and p.jerk <= pilot.JERK_LIMIT]
        start = hints[-1].stamp if hints else retry[0].stamp
        end = next(p.stamp for p in points if p.stamp > retry[-1].stamp)
        assert end - start < pilot.MIN_DURATION
        print(f"  {drive.profile} {drive.key}: interrupted entry, "
              f"retry {start // MS}–{end // MS} ms, duration {(end - start) // MS} ms")


def main():
    if not __debug__:
        raise RuntimeError("Run verification with Python assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", type=Path, default=DEFAULT_PROBE)
    args = parser.parse_args()
    reduction.validate()
    drives = list(original_drives())
    results = verify(args.probe, drives)
    check_baseline(drives, results)
    for strict in (True, False):
        score(drives, results, strict, 100)

    fresh = list(fresh_drives())
    assert len(fresh) == 180 and sum(len(d.targets) for d in fresh) == 140
    results = verify(args.probe, fresh)
    for shift in (0, 100):
        for strict in (True, False):
            score(fresh, results, strict, shift)
    diagnose_empty_drives(fresh, results)


if __name__ == "__main__":
    main()
