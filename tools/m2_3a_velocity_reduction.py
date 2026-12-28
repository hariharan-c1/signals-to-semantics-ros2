#!/usr/bin/env python3
"""M2.3A synthetic comparison of three velocity reductions at the same closure."""

from collections import Counter
from statistics import mean, median
from typing import NamedTuple

import m2_3a_conditioning_pilot as pilot
import m2_3a_trigger_comparison as trigger
from m2_3a_conditioning_pilot import MS, Event


WINDOW = 200 * MS
RULES = ("A only", "Assisted")
METHODS = ("A", "B", "C")
CONTROL = "below cutoff"


class Observation(NamedTuple):
    stamp: int
    raw: float
    ema: float


def reductions(event, history):
    """History contains only observations delivered in the current segment."""
    assert history[-1].stamp <= event.confirmed
    start = next(i for i, p in enumerate(history) if p.stamp == event.start)
    end = next(p for p in history if p.stamp == event.end)
    before = [p.raw for p in history if event.start - WINDOW <= p.stamp < event.start]
    after = [p.raw for p in history if event.end < p.stamp <= event.end + WINDOW]
    return {
        "A": history[start].ema - end.ema,
        "B": history[start - 1].ema - end.ema if start else None,
        "C": median(before) - median(after) if before and after else None,
    }


def measure(samples, rule):
    history = []
    candidates = []

    def stream():
        observations = iter(samples)
        for point in pilot.condition(samples, "EMA"):
            if point.velocity is None:
                # The detector closes a pending run before consuming the new segment.
                yield point
                history.clear()
                continue
            stamp, raw = next(observations)
            assert stamp == point.stamp
            history.append(Observation(stamp, raw, point.velocity))
            yield point

    def record(event):
        candidates.append((event, reductions(event, history)))

    baseline = trigger.detect(stream(), rule, on_candidate=record)
    assert accepted(candidates, "A") == baseline.events
    return candidates


def accepted(candidates, method):
    return [event for event, drops in candidates
            if drops[method] is not None and drops[method] >= pilot.MIN_DROP]


def validate():
    trigger.validate()
    # Distinct values at the endpoints expose incorrect inclusion and exclusion.
    history = [Observation(ms * MS, raw, ema) for ms, raw, ema in (
        (0, 100, 10), (1, 13, 10), (150, 11, 12), (201, 90, 11),
        (400, 50, 10), (501, 80, 9), (551, 7, 9), (701, 9, 8), (702, 40, 8))]
    event = Event(201 * MS, 501 * MS, 702 * MS)
    assert reductions(event, history) == {"A": 2, "B": 3, "C": 4}
    assert reductions(event, history[3:]) == {"A": 2, "B": None, "C": None}
    assert reductions(event, history[:6])["C"] is None
    assert reductions(event, history[2:7])["C"] == 4
    assert accepted([(event, {"C": None})], "C") == []
    assert accepted([(event, {"C": .8})], "C") == [event]

    # A pending run closes on a gap. The next segment cannot supply post samples.
    samples = [(i * pilot.STEP, 15 - .2 * min(i, 12)) for i in range(17)]
    for rule in RULES:
        assert measure(samples, rule) == []
        closed = measure(samples + [(1100 * MS, 0)], rule)
        assert len(closed) == 1
        candidate, drops = closed[0]
        assert candidate.end == 800 * MS and candidate.confirmed == 1100 * MS
        assert drops["C"] is None
        assert measure(samples[:12] + [(1000 * MS, 0)], rule) == []


def evaluate(rule):
    profiles = {**trigger.PROFILES, CONTROL: ((2, 2.30, -2.5),)}
    totals = {method: Counter() for method in METHODS}
    timing = {method: [] for method in METHODS}
    drives = Counter()
    control_hits = []
    for grid, noise, name, samples, targets in trigger.fixtures(profiles):
        drives[name] += 1
        stamp, velocity = samples[-1]
        extended = samples + [(stamp + i * pilot.STEP, velocity) for i in range(1, 21)]
        candidates = measure(extended, rule)
        # Replay immediately before and at each decision, and before the steady tail.
        cutoffs = {stamp}
        for event, _ in candidates:
            first_close = next(t for t, _ in extended if t > event.end + pilot.MERGE)
            assert event.confirmed == first_close
            cutoffs.update((event.confirmed - 1, event.confirmed))
        for cutoff in cutoffs:
            prefix = [sample for sample in extended if sample[0] <= cutoff]
            assert measure(prefix, rule) == [c for c in candidates if c[0].confirmed <= cutoff]

        if name == "short":
            assert len(candidates) == 1
        if name == "short" and grid == "regular" and noise == "clean":
            event, drops = candidates[0]
            print("Clean short start/end/confirmation (ms)", [t / MS for t in event])
            print("Drops (m/s)", {key: round(value, 6) for key, value in drops.items()})

        for method in METHODS:
            counts = totals[method]
            events = accepted(candidates, method)
            counts["unavailable"] += sum(drops[method] is None for _, drops in candidates)
            if name == CONTROL:
                counts["supplemental FP"] += len(events)
                counts[grid] += len(events)
                if events:
                    control_hits.append((method, grid, noise))
                continue
            matched = pilot.match(events, targets)
            counts["TP"] += len(matched)
            counts["FP"] += len(events) - len(matched)
            counts["misses"] += len(targets) - len(matched)
            counts[name] += len(matched) if targets else len(events)
            if name == "short":
                counts["qualified"] += len(candidates)
                counts["passed"] += len(events)
                counts["unmatched"] += len(events) - len(matched)
                counts["eligible"] += len(pilot.match([e for e, _ in candidates], targets))
            for event, target in matched:
                timing[method].append((abs(event.start - target.start), abs(event.end - target.end),
                                       event.confirmed - event.end, event.confirmed - target.end))

    assert drives == Counter({name: 24 for name in profiles})
    assert totals["A"]["TP"] == (49 if rule == "Assisted" else 48)
    assert totals["A"]["FP"] == 0
    print("Supplemental detections (method, grid, noise)", control_hits)
    print("Method | TP FP misses | clear interrupted cruiseFP mildFP | short qualified "
          "eligible passed matched unmatched | supplemental FP regular irregular | unavailable")
    for method, counts in totals.items():
        print(method, counts["TP"], counts["FP"], counts["misses"], "|",
              counts["clear"], counts["interrupted"], counts["cruise"], counts["mild"], "|",
              counts["qualified"], counts["eligible"], counts["passed"], counts["short"],
              counts["unmatched"], "|", counts["supplemental FP"], counts["regular"],
              counts["irregular"], "|", counts["unavailable"])
    print("Matched means (ms): absolute start/end errors, confirmation from detected/physical end")
    for method, errors in timing.items():
        print(method, [round(mean(column) / MS, 1) for column in zip(*errors)])


if __name__ == "__main__":
    validate()
    for trigger_rule in RULES:
        print(trigger_rule)
        evaluate(trigger_rule)
    print("Baseline, median boundaries, missing evidence, gaps and prefix checks passed.")
