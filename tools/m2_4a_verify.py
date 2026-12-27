#!/usr/bin/env python3
"""Compare the C++ window manager with an independent definition of its contract.

The contract is M2.4A with the M2.4B rule for a restarted detector.

The C++ core updates state sample by sample. This reference instead looks back over
the whole call sequence and applies each rule directly, so the two share no algorithm.
"""

import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from pathlib import Path
from random import Random
import subprocess
from typing import NamedTuple

import m2_3b_verify as braking
from m2_3a_conditioning_pilot import MS


DEFAULT_PROBE = (Path(__file__).resolve().parents[1] /
                 "sts_ws/build/sts_window_manager_cpp/window_probe")
LOW, HIGH = -2**63, 2**63 - 1
SECOND = 1000 * MS


class Config(NamedTuple):
    pre: int = 2 * SECOND
    post: int = 2 * SECOND
    keep: int = 30 * SECOND
    gap: int = 250 * MS
    history: int = 4096
    samples: int = 4096
    pending: int = 16


class Window(NamedTuple):
    call: int  # Position of the call that returned this window.
    number: int
    reason: str
    start: int
    end: int
    decision: int
    start_covered: bool
    end_covered: bool
    gap: bool
    truncated: bool
    complete: bool
    samples: tuple


def finite(value):
    return value is None or abs(value) < float("inf")


def reference(config, calls):
    """Return the windows and telemetry implied by the contract for one call sequence."""
    accepted = []  # (call index, sample)
    events = []    # (call index, event)
    count = Counter()
    finished = None
    for index, (kind, *data) in enumerate(calls):
        if kind == "f":
            finished = index if finished is None else finished
        elif finished is not None:
            count["late samples" if kind == "s" else "late events"] += 1
        elif kind == "s":
            if not all(map(finite, data[1:])):
                count["invalid samples"] += 1
            elif accepted and data[0] <= accepted[-1][1][0]:
                count["old samples"] += 1
            else:
                accepted.append((index, tuple(data)))
        else:
            number, start, end, confirmed = data
            last = events[-1][1] if events else (0, 0, 0, None)
            if not (number and start < end < confirmed and
                    start - config.pre >= LOW and end + config.post <= HIGH):
                count["invalid events"] += 1
            elif events and confirmed <= last[3]:
                count["stale events"] += 1
            else:
                restarted = number <= last[0]
                count["restarts"] += restarted
                count["skipped"] += number - (0 if restarted else last[0]) - 1
                events.append((index, tuple(data)))

    stamps = [sample[0] for _, sample in accepted]
    arrivals = [index for index, _ in accepted]
    end_of_calls = len(calls)

    def retained(call):
        """Give the first retained and the end position after this many calls."""
        stop = bisect_left(arrivals, call)
        if not stop:
            return 0, 0
        in_time = bisect_left(stamps, stamps[stop - 1] - config.keep)
        return max(in_time, stop - config.history), stop

    # Closing calls: natural readiness first, then capacity in acceptance order.
    ready = {}
    for index, (_, start, end, confirmed) in events:
        bound = max(end + config.post, confirmed)
        ready[index] = next((max(c, index) for c, s in accepted if s[0] >= bound), end_of_calls)
    closing = {}
    for index, event in events:
        waiting = [i for i, _ in events if i < index and closing.get(i, ready[i]) > index]
        if ready[index] != index and len(waiting) == config.pending:
            closing[waiting[0]] = index
    result = []
    for order, (index, event) in enumerate(events):
        number, start, end, confirmed = event
        lower, upper = start - config.pre, end + config.post
        call = min(closing.get(index, ready[index]), end_of_calls)
        still_open = call == end_of_calls and finished is None
        if call == end_of_calls:
            reason, call = "EndOfInput", call if finished is None else finished
        else:
            reason = "CapacityLimit" if index in closing else "Ready"
        first, seen = retained(index)
        stop = bisect_right(arrivals, call)
        inside = [s for _, s in accepted[first:stop] if lower <= s[0] <= upper]
        lost = any(t >= lower for t in stamps[:first])
        pairs = zip(stamps[max(first - 1, 0):stop], stamps[max(first - 1, 0) + 1:stop])
        gap = any(b - a > config.gap and a < upper and b > lower for a, b in pairs)
        latest = stamps[stop - 1] if stop else None
        begins = bool(stop) and stamps[0] <= lower and not lost
        ends = latest is not None and latest >= upper
        truncated = len(inside) > config.samples
        count["truncated"] += max(0, len(inside) - config.samples)
        if still_open:
            continue  # Its losses are already counted, but nothing was returned.
        if reason == "Ready":
            decision = next(t for t in stamps[first:] if t >= max(upper, confirmed))
        else:
            decision = max(confirmed, latest if stop else confirmed)
            if reason == "CapacityLimit":
                decision = max(decision, dict(events)[call][3])
        result.append((call, order, Window(
            call, number, reason, lower, upper, decision, begins, ends, gap, truncated,
            begins and ends and bool(inside) and not gap and not truncated,
            tuple(inside[:config.samples]))))
        count[reason] += 1

    sizes = [stop - first for first, stop in (retained(i + 1) for i, _ in accepted)]
    evicted_by_count = 0
    previous = 0
    for position, (index, _) in enumerate(accepted):
        old = bisect_left(stamps, stamps[position] - config.keep)
        kept = max(previous, old)
        if position + 1 - kept > config.history:
            evicted_by_count += 1
            kept += 1
        previous = kept
    occupancy = [sum(i <= at < min(closing.get(i, ready[i]), end_of_calls) for i, _ in events)
                 for at, _ in events]
    telemetry = (
        len(accepted), count["invalid samples"], count["old samples"],
        sum(b - a > config.gap for a, b in zip(stamps, stamps[1:])), evicted_by_count,
        count["truncated"], len(events), count["invalid events"], count["stale events"],
        count["skipped"], count["late samples"], count["late events"], count["Ready"],
        count["CapacityLimit"], count["EndOfInput"], max(sizes, default=0),
        max(occupancy, default=0), count["restarts"])
    return [window for _, _, window in sorted(result, key=lambda r: r[:2])], telemetry


def number(text):
    return None if text == "NA" else float(text)


def run(probe, cases):
    lines = []
    for index, (config, calls) in enumerate(cases):
        lines.append(" ".join(map(str, (index, *config, len(calls)))))
        for kind, *data in calls:
            lines.append(" ".join([kind, *("NA" if v is None else repr(v) for v in data)]))
    output = subprocess.run([probe], input="\n".join(lines) + "\n", text=True,
                            stdout=subprocess.PIPE, check=True).stdout
    windows = [[] for _ in cases]
    telemetry = [None] * len(cases)
    for line in output.splitlines():
        kind, index, *fields = line.split()
        if kind == "T":
            telemetry[int(index)] = tuple(map(int, fields))
            continue
        flags = [f == "1" for f in fields[6:11]]
        values = fields[11:]
        samples = tuple((int(values[i]), *map(number, values[i + 1:i + 4]))
                        for i in range(0, len(values), 4))
        windows[int(index)].append(
            Window(*map(int, fields[:2]), fields[2], *map(int, fields[3:6]), *flags, samples))
    return windows, telemetry


def random_case(seed):
    rng = Random(seed)
    unit = rng.choice((1, MS))
    pre, post = rng.randint(0, 30), rng.randint(0, 30)
    # Odd seeds stress loss and capacity. Even seeds are mostly healthy streams.
    # Every fourth seed confirms long after a short post-context, so that a window
    # can hold all its data before it is ready.
    harsh = seed % 2
    slow = seed % 4 == 0
    post = rng.randint(0, 3) if slow else post
    config = Config(
        pre * unit, post * unit, (max(pre, 1) + rng.randint(0 if harsh else 60, 90)) * unit,
        (rng.randint(1, 8) if harsh else 9) * unit, rng.choice((1, 5, 20) if harsh else (99,)),
        rng.choice((1, 5, 20) if harsh else (99,)), rng.randint(1, 4))
    clock = rng.randint(-200, 100)
    confirmed = clock
    event = 0
    calls = []
    for _ in range(rng.randint(0, 120)):
        draw = rng.random()
        if draw < .80:
            uneven = harsh or rng.random() < .1
            clock += rng.choice((1, 1, 2, 2, 3, 5, 9, 14) if uneven else (1, 2))
            stamp = clock - rng.choice((0,) * 12 + (1, 6))
            values = [rng.choice((-.05, 0.0, 3.5, 12.25)), rng.choice((None, -1.5, 0.0)),
                      rng.choice((None, 2.5))]
            if rng.random() < .04:
                values[rng.randrange(3)] = rng.choice((float("nan"), float("inf")))
            calls.append(("s", stamp * unit, *values))
        elif draw < .995:
            event += rng.choice((1,) * 8 + (0, 2, -1))
            confirmed = max(confirmed + rng.choice((0, 1, 4, 9)),
                            clock + rng.randint(-40 if harsh else -8, 12))
            confirmed = max(confirmed, clock + 12) if slow else confirmed
            end = confirmed - (rng.randint(12, 24) if slow else rng.choice((1, 1, 2, 5, 0)))
            start = end - rng.choice((1, 3, 8, 20, 0))
            calls.append(("e", max(event, 0), start * unit, end * unit, confirmed * unit))
            event = max(event, 0)
        else:
            calls.append(("f",))
    calls += [("f",)] * rng.choice((0, 1, 1, 1, 2))
    return config, calls


def check(probe, cases, label):
    windows, telemetry = run(probe, cases)
    assert run(probe, cases) == (windows, telemetry), "replay differed"
    totals = Counter()
    for index, (config, calls) in enumerate(cases):
        expected, counts = reference(config, calls)
        assert windows[index] == expected, (label, index, config, windows[index], expected)
        assert telemetry[index] == counts, (label, index, config, telemetry[index], counts)
        for w in expected:
            totals[w.reason, "complete" if w.complete else "partial"] += 1
            for name in ("start_covered", "end_covered"):
                totals["missing", name[:-8]] += not getattr(w, name)
            for name in ("gap", "truncated"):
                totals["found", name] += getattr(w, name)
    print(f"{label}: {len(cases)} sequences, {sum(map(len, windows))} windows, exact agreement")
    print("  " + ", ".join(f"{a} {b} {n}" for (a, b), n in sorted(totals.items()) if n))
    if label == "random":
        print(f"  detector restarts {sum(counts[-1] for counts in telemetry)}")
        # Every combination must really occur.
        assert all(totals[r, c] > 100 for r in ("Ready", "CapacityLimit", "EndOfInput")
                   for c in ("complete", "partial")), totals
    return windows


def content(groups):
    """Drop the call position, which has to differ between delivery orders."""
    return [[window._replace(call=0) for window in group] for group in groups]


def deliver(samples, events, delay):
    """Merge both streams with each event arriving this long after its confirmation."""
    calls = [((stamp, 0), ("s", stamp, speed, None, None)) for stamp, speed in samples]
    calls += [((e.event.confirmed + delay, 1), ("e", e.number, *e.event)) for e in events]
    return [call for _, call in sorted(calls, key=lambda c: c[0])] + [("f",)]


def check_detector_drives(probe):
    """Use the M2.3A and M2.3B drives with candidates from the Python detector reference."""
    drives = list(braking.original_drives()) + list(braking.fresh_drives())
    records = [list(braking.reference(drive)) for drive in drives]
    connected = [(Config(), [("d", *s) for s in d.samples] + [("f",)]) for d in drives]
    actual, _ = run(probe, connected)
    base = None
    for name, delay in (("on time", 0), ("just before its ego sample", -1),
                        ("1 s late", SECOND), ("3 s late", 3 * SECOND)):
        cases = [(Config(), deliver(d.samples, r, delay)) for d, r in zip(drives, records)]
        windows = content(check(probe, cases, f"detector drives, event {name}"))
        closed = [[w for w in group if w.reason == "Ready"] for group in windows]
        base = base or closed
        assert closed == base, "delivery order changed a ready window"
        if delay == 0:
            assert content(actual) == windows, "connected detector differed"
    evidence = Counter(r.evidence for group in records for r in group)
    assert sum(evidence.values()) == sum(map(len, actual))
    print("  one window per candidate, evidence", dict(evidence))


def check_retention(probe):
    """Reproduce the study behind the approved 30 s and 4096 sample amendment."""
    stops = [(speed / 3.6, rate) for speed in (50, 80, 100, 130) for rate in (1.5, 2, 3, 6)]
    for hz in (20, 50, 100):
        drives = []
        for speed, rate in stops:
            count = round((9 + speed / rate) * hz)
            drives.append([(i * SECOND // hz, max(0.0, speed - rate * max(0, i / hz - 5)))
                           for i in range(count + 1)])
        for keep, cap, expected in ((15, 2048, 11), (30, 4096, 16)):
            config = Config(keep=keep * SECOND, history=cap, samples=cap)
            windows, _ = run(probe, [(config, [("d", *s) for s in d]) for d in drives])
            assert all(len(group) == 1 for group in windows)
            complete = sum(group[0].complete for group in windows)
            largest = max(len(group[0].samples) for group in windows)
            print(f"stops at {hz} Hz, keep {keep} s, cap {cap}: "
                  f"{complete}/16 complete, largest window {largest}")
            assert complete == expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", type=Path, default=DEFAULT_PROBE)
    parser.add_argument("--cases", type=int, default=5000)
    args = parser.parse_args()
    check(args.probe, [random_case(seed) for seed in range(args.cases)], "random")
    check_detector_drives(args.probe)
    check_retention(args.probe)


if __name__ == "__main__":
    main()
