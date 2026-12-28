#!/usr/bin/env python3
"""Synthetic M2.3A trigger probes. Run from the repository root with python3 -B."""

from itertools import accumulate, cycle, islice
from random import Random
from statistics import mean
from typing import NamedTuple

import m2_3a_conditioning_pilot as pilot
from m2_3a_conditioning_pilot import MS, SECOND, Event, Point


RULES = ("OR", "A only", "Assisted", "Hysteresis")
METHODS = ("raw", "EMA")
HINT_LIMIT = 100 * MS
SUSTAIN = 100 * MS
EXIT_LIMIT = -0.8
GRIDS = {"regular": (50,), "irregular": (35, 65, 45, 55)}
CYCLIC = (0, .08, -.06, .04, -.08, .02, -.04, .06)
PROFILES = {
    "cruise": (),
    "mild": ((2, 4, -.65),),
    "clear": ((2, 3, -3),),
    "interrupted": ((2, 2.65, -3), (2.8, 3.45, -3)),
    "short": ((2, 2.30, -3),),
}


class Interval(NamedTuple):
    start: int
    end: int


class Outcome(NamedTuple):
    events: list
    discarded: int
    state: str


def fixtures(profiles=PROFILES):
    for grid, steps in GRIDS.items():
        stamps = list(accumulate(islice(cycle(steps), 160), initial=0))
        assert stamps[-1] == 8000
        errors = {
            "clean": [0] * len(stamps),
            "cyclic": list(islice(cycle(CYCLIC), len(stamps))),
        }
        for seed in range(10):
            rng = Random(seed)
            errors[seed] = [rng.uniform(-.08, .08) for _ in stamps]
        for name, intervals in profiles.items():
            targets = []
            if name in ("clear", "interrupted", "short"):
                targets = [Interval(2 * SECOND, round(intervals[-1][1] * SECOND))]
            for noise, offsets in errors.items():
                samples = []
                for stamp, error in zip(stamps, offsets):
                    change = sum(a * max(0, min(stamp / 1000, end) - start)
                                 for start, end, a in intervals)
                    samples.append((stamp * MS, 15 + change + error))
                yield grid, noise, name, samples, targets


def detect(points, rule, *, on_candidate=None):
    """Track the pilot's run and provisional end, plus tentative assisted onset."""
    events = []
    discarded = 0
    start = end = None
    hint = first_acc = None

    def close(ready):
        if end.stamp - start.stamp < pilot.MIN_DURATION:
            return
        event = Event(start.stamp, end.stamp, ready)
        if on_candidate is not None:
            on_candidate(event)
        if start.velocity - end.velocity >= pilot.MIN_DROP:
            events.append(event)

    for point in points:
        if point.velocity is None:
            if end is not None:
                close(point.ready)
            elif start is not None:
                discarded += 1
            start = end = hint = first_acc = None
            continue
        if end is not None and point.stamp - end.stamp > pilot.MERGE:
            close(point.ready)
            start = end = None

        active = start is not None and end is None
        limit = EXIT_LIMIT if rule == "Hysteresis" and active else pilot.ACC_LIMIT
        braking = point.acceleration is not None and point.acceleration <= limit
        if rule == "OR":
            braking = pilot.flagged(point)
        if rule == "Assisted" and start is None:
            if first_acc is None and hint is not None and point.stamp - hint.stamp > HINT_LIMIT:
                hint = None
            if not braking:
                if first_acc is not None:
                    first_acc = hint = None
                if point.jerk is not None and point.jerk <= pilot.JERK_LIMIT:
                    hint = point
                continue
            if first_acc is None:
                first_acc = point
            if point.stamp - first_acc.stamp >= SUSTAIN:
                start = hint or first_acc
                hint = first_acc = None
            continue

        if braking:
            if start is None:
                start = point
            end = None
        elif active:
            end = point

    state = "idle"
    if start is not None:
        state = "run" if end is None else "pending"
    elif first_acc is not None:
        state = "tentative"
    elif hint is not None:
        state = "hint"
    return Outcome(events, discarded, state)


def validate():
    pilot.validate()
    for _, samples in pilot.traces():
        for method in METHODS:
            points = list(pilot.condition(samples, method))
            assert detect(points, "OR")[:2] == pilot.detect(points)

    def point(ms, acceleration, jerk=0, velocity=10):
        return Point(ms * MS, ms * MS, velocity, acceleration, jerk)

    hint = point(0, 0, -8)
    onset = [hint, point(100, -2), point(150, -2), point(200, -2)]
    assert detect([hint, point(101, 0)], "Assisted").state == "idle"
    assert detect(onset[:-1], "Assisted").state == "tentative"
    assert detect(onset[:-1] + [point(200, 0)], "Assisted").state == "idle"
    assert detect(onset, "Assisted").state == "run"
    # Jerk alone ends the qualified run and cannot reopen or extend it.
    pending = onset + [point(300, 0, -8, 9), point(500, 0, -8, 9)]
    assert detect(pending, "Assisted").state == "pending"
    assert detect(pending + [point(501, 0)], "Assisted").events == [
        Event(0, 300 * MS, 501 * MS)]
    gap = point(600, None, None, None)
    assert detect(onset + [gap], "Assisted") == Outcome([], 1, "idle")
    assert detect(onset[:2] + [gap], "Assisted") == Outcome([], 0, "idle")
    assert detect([point(0, -1)], "Hysteresis").state == "idle"
    run = [point(0, -2), point(50, EXIT_LIMIT)]
    assert detect(run, "Hysteresis").state == "run"
    assert detect(run + [point(100, -.79), point(150, -1)], "Hysteresis").state == "pending"
    for rule in RULES:
        pending = [point(0, -2), point(100, -2), point(300, 0, 0, 9)]
        merged = pending + [point(500, -2), point(600, 0, 0, 8), point(800, 0)]
        assert detect(merged, rule) == Outcome([], 0, "pending")
        after = Point(800 * MS + 1, 800 * MS + 1, 8, 0, 0)
        assert detect(merged + [after], rule).events == [Event(0, 600 * MS, after.stamp)]
        assert detect(pending + [gap], rule) == Outcome([Event(0, 300 * MS, gap.ready)], 0, "idle")


class Score(NamedTuple):
    grid: str
    noise: str
    fixture: str
    before: str
    after: str
    late: int
    matches: list
    false_positives: int
    misses: int


def evaluate():
    scores = {(method, rule): [] for method in METHODS for rule in RULES}
    mentor_inputs = {
        ("regular", "mild"): "mild decel",
        ("irregular", "clear"): "irregular timestamps",
    }
    original_traces = dict(pilot.traces())
    for grid, noise, name, samples, targets in fixtures():
        mentor_case = noise == "cyclic" and (grid, name) in mentor_inputs
        if mentor_case:
            assert samples == original_traces[mentor_inputs[grid, name]]
        stamp, velocity = samples[-1]
        tail = [(stamp + i * pilot.STEP, velocity) for i in range(1, 21)]
        extended = samples + tail
        for method in METHODS:
            points = list(pilot.condition(extended, method))
            original = points[:len(samples)]
            assert original == list(pilot.condition(samples, method))
            # Recompute prefixes around onset, braking, recovery and the steady tail.
            prefixes = []
            for count in (40, 43, 47, 53, 62, 70, 81, 101, 162, 166):
                prefix = list(pilot.condition(extended[:count], method))
                assert prefix == points[:count]
                prefixes.append(prefix)
            for rule in RULES:
                before = detect(original, rule)
                after = detect(points, rule)
                assert before.events == [e for e in after.events if e.confirmed <= stamp]
                if rule == "OR":
                    assert before[:2] == pilot.detect(original)
                    assert after[:2] == pilot.detect(points)
                    if mentor_case:
                        assert before == Outcome([], 0, "run")
                        assert after == Outcome([Event(100 * MS, 8050 * MS, 8300 * MS)], 0, "idle")
                for prefix in prefixes:
                    expected = [e for e in after.events if e.confirmed <= prefix[-1].stamp]
                    assert detect(prefix, rule).events == expected
                matches = pilot.match(after.events, targets)
                scores[method, rule].append(Score(
                    grid, "random" if isinstance(noise, int) else noise, name,
                    before.state, after.state, len(after.events) - len(before.events),
                    matches, len(after.events) - len(matches), len(targets) - len(matches)))
    return scores


def counts(rows):
    return (sum(len(row.matches) for row in rows), sum(row.false_positives for row in rows),
            sum(row.misses for row in rows))


def report(scores):
    print("TP/FP/miss | FP cruise/mild | run/pending/hint/tentative at 8s and 9s | tail events")
    for key, rows in scores.items():
        assert len(rows) == 120
        controls = [sum(r.false_positives for r in rows if r.fixture == name)
                    for name in ("cruise", "mild")]
        states = ("run", "pending", "hint", "tentative")
        before = [sum(r.before == state for r in rows) for state in states]
        after = [sum(r.after == state for r in rows) for state in states]
        print(*key, counts(rows), controls, before, after, sum(r.late for r in rows))

    print("Matched means (ms): absolute start/end errors, confirmation from detected/physical end")
    for key, rows in scores.items():
        pairs = [pair for row in rows for pair in row.matches]
        errors = [(abs(e.start - t.start), abs(e.end - t.end),
                   e.confirmed - e.end, e.confirmed - t.end) for e, t in pairs]
        means = [f"{mean(column) / MS:.1f}" for column in zip(*errors)]
        print(*key, *means)

    print("EMA mean absolute onset error (ms) on clear and interrupted matches")
    for rule in RULES:
        errors = [abs(e.start - t.start) / MS for r in scores["EMA", rule]
                  if r.fixture in ("clear", "interrupted") for e, t in r.matches]
        print(rule, len(errors), f"{mean(errors):.1f}")

    print("TP/FP/miss by grid and noise; then by positive fixture")
    for key, rows in scores.items():
        print(*key)
        for grid in GRIDS:
            by_noise = [counts([r for r in rows if r.grid == grid and r.noise == noise])
                        for noise in ("clean", "cyclic", "random")]
            print(grid, "clean, cyclic, random", *by_noise)
        by_fixture = [counts([r for r in rows if r.fixture == name])
                      for name in ("clear", "interrupted", "short")]
        print("clear, interrupted, short", *by_fixture)


if __name__ == "__main__":
    validate()
    report(evaluate())
    print("Pilot equivalence, mentor examples, state transitions and prefix checks passed.")
