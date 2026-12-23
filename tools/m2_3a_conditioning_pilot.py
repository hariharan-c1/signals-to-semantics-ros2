#!/usr/bin/env python3
"""M2.3A synthetic experiment; no ROS or third-party dependencies."""

from collections import deque
from math import expm1, isclose, sqrt
from typing import NamedTuple, Optional


MS = 1_000_000
SECOND = 1_000_000_000
STEP = 50 * MS
GAP = 250 * MS
MERGE = 200 * MS
MIN_DURATION = 250 * MS
MIN_DROP = 0.8
ACC_LIMIT = -1.3355918960530604
JERK_LIMIT = -6.227569436108014
TAU = 0.15
SG_WEIGHTS = (-21, 14, 39, 54, 59, 54, 39, 14, -21)
METHODS = ("raw", "EMA", "SG")


class Point(NamedTuple):
    stamp: int
    ready: int
    velocity: Optional[float]  # None marks the arrival of a discontinuity.
    acceleration: Optional[float]
    jerk: Optional[float]


class Event(NamedTuple):
    start: int
    end: int
    confirmed: int


def traces():
    noise = (0, .08, -.06, .04, -.08, .02, -.04, .06)
    specifications = (
        ("noisy cruise", (), True),
        ("mild decel", ((2, 4, -.65),), True),
        ("clear braking", ((2, 3, -3),), False),
        ("interrupted braking", ((2, 2.65, -3), (2.8, 3.45, -3)), False),
        ("irregular timestamps", ((2, 3, -3),), True),
        ("gap reset", ((2, 4, -3),), False),
    )
    for name, intervals, noisy in specifications:
        stamps = [0]
        increments = (35, 65, 45, 55) if name == "irregular timestamps" else (50,)
        while stamps[-1] < 8 * SECOND:
            stamps.append(stamps[-1] + increments[(len(stamps) - 1) % len(increments)] * MS)
        if name == "gap reset":
            stamps = [stamp for stamp in stamps if not 3000 * MS <= stamp <= 3450 * MS]
        samples = []
        for index, stamp in enumerate(stamps):
            time = stamp / SECOND
            velocity = 15 + sum(a * max(0, min(time, end) - start)
                                for start, end, a in intervals)
            samples.append((stamp, velocity + (noise[index % len(noise)] if noisy else 0)))
        yield name, samples


def condition(samples, method):
    """Consume samples sequentially. Every output declares its availability."""
    history = None
    last_stamp = None
    stencil = deque(maxlen=13)
    for stamp, velocity in samples:
        if last_stamp is not None:
            dt_ns = stamp - last_stamp
            assert dt_ns > 0
            if dt_ns > GAP:
                history = None
                stencil.clear()
                yield Point(stamp, stamp, None, None, None)
            elif method == "SG" and dt_ns != STEP:
                raise ValueError("SG reference requires a uniform 20 Hz segment")
        last_stamp = stamp

        if method == "SG":
            stencil.append((stamp, velocity))
            if len(stencil) < stencil.maxlen:
                continue
            values = [sample[1] for sample in stencil]
            smoothed = [sum(w * v for w, v in zip(SG_WEIGHTS, values[i:i + 9])) / 231
                        for i in range(5)]
            dt = STEP / SECOND
            yield Point(stencil[6][0], stamp, smoothed[2],
                        (smoothed[3] - smoothed[1]) / (2 * dt),
                        (smoothed[4] - 2 * smoothed[2] + smoothed[0]) / (4 * dt * dt))
            continue

        acceleration = jerk = None
        if history is not None:
            previous_stamp, previous_velocity, previous_acceleration = history
            dt = (stamp - previous_stamp) / SECOND
            if method == "EMA":
                alpha = -expm1(-dt / TAU)
                velocity = previous_velocity + alpha * (velocity - previous_velocity)
            acceleration = (velocity - previous_velocity) / dt
            if previous_acceleration is not None:
                jerk = (acceleration - previous_acceleration) / dt
        history = (stamp, velocity, acceleration)
        yield Point(stamp, stamp, velocity, acceleration, jerk)


def flagged(point):
    return ((point.acceleration is not None and point.acceleration <= ACC_LIMIT)
            or (point.jerk is not None and point.jerk <= JERK_LIMIT))


def detect(points):
    """Draft event rules, with pilot-only gap discard and EOF policy."""
    events = []
    discarded = 0
    start = end = None

    def close(ready):
        if (end.stamp - start.stamp >= MIN_DURATION
                and start.velocity - end.velocity >= MIN_DROP):
            events.append(Event(start.stamp, end.stamp, ready))

    for point in points:
        if point.velocity is None:
            if end is not None:
                close(point.ready)
            elif start is not None:
                discarded += 1
            start = end = None
            continue
        if end is not None and point.stamp - end.stamp > MERGE:
            close(point.ready)
            start = end = None
        if flagged(point):
            if start is None:
                start = point
            end = None
        elif start is not None and end is None:
            end = point
    return events, discarded


def match(candidate, reference):
    pairs = []
    for i, event in enumerate(candidate):
        for j, target in enumerate(reference):
            intersection = max(0, min(event.end, target.end) - max(event.start, target.start))
            union = max(event.end, target.end) - min(event.start, target.start)
            iou = intersection / union
            if iou >= .5:
                pairs.append((-iou, i, j))
    used_i, used_j = set(), set()
    matches = []
    for _, i, j in sorted(pairs):
        if i not in used_i and j not in used_j:
            matches.append((candidate[i], reference[j]))
            used_i.add(i)
            used_j.add(j)
    return matches


def close_to(actual, expected):
    assert isclose(actual, expected, rel_tol=0, abs_tol=1e-9), (actual, expected)


def validate():
    raw = list(condition([(i * 100 * MS, v) for i, v in
                          enumerate((10, 10, 9.8, 9.6, 9.4))], "raw"))
    assert [(p.acceleration is None, p.jerk is None) for p in raw] == [
        (True, True), (False, True), (False, False), (False, False), (False, False)]
    for p, expected in zip(raw[1:], (0, -2, -2, -2)):
        close_to(p.acceleration, expected)
    for p, expected in zip(raw[2:], (-20, 0, 0)):
        close_to(p.jerk, expected)
    for method in ("raw", "EMA"):
        points = list(condition([(0, 10), (100 * MS, 9), (350 * MS, 8),
                                 (600 * MS + 1, 7), (650 * MS + 1, 6)], method))
        assert points[2].jerk is not None  # Equality remains continuous.
        assert points[3] == Point(600 * MS + 1, 600 * MS + 1, None, None, None)
        assert points[4] == Point(600 * MS + 1, 600 * MS + 1, 7, None, None)
        assert points[5].acceleration is not None and points[5].jerk is None
        if method == "EMA":
            close_to(points[1].velocity, 10 + expm1(-.1 / TAU))
            close_to(points[5].velocity, 7 + expm1(-.05 / TAU))
    quadratic = [(i * STEP, 8 + 2 * (i * .05) + 3 * (i * .05)**2) for i in range(25)]
    sg = list(condition(quadratic, "SG"))
    assert len(sg) == 13
    for p in sg:
        time = p.stamp / SECOND
        assert p.ready - p.stamp == 6 * STEP
        close_to(p.velocity, 8 + 2 * time + 3 * time**2)
        close_to(p.acceleration, 2 + 6 * time)
        close_to(p.jerk, 6)
    # Exact merge equality extends the run; strict confirmation waits another ns.
    flags = [(0, 10, -3), (250 * MS, 9, 0), (450 * MS, 9, -3),
             (700 * MS, 8, 0), (900 * MS, 8, 0), (900 * MS + 1, 8, 0)]
    points = [Point(t, t, v, a, None) for t, v, a in flags]
    assert detect(points[:-1]) == ([], 0)
    assert detect(points) == ([Event(0, 700 * MS, 900 * MS + 1)], 0)
    assert detect(points[:1] + [Point(500 * MS, 500 * MS, None, None, None)]) == ([], 1)
    assert detect(points[:1]) == ([], 0)
    assert match([Event(0, 100, 200)], [Event(50, 100, 200)])
    assert not match([Event(0, 100, 200)], [Event(51, 100, 200)])
    for method in METHODS:
        cruise = list(condition([(i * STEP, 10) for i in range(30)], method))
        assert not any(map(flagged, cruise)) and detect(cruise) == ([], 0)


def ratio(numerator, denominator):
    return f"{numerator / denominator:.2f}" if denominator else "—"


def main():
    validate()
    print("Analytic, gap, confirmation, matching and cruise checks passed.")
    print("Trace | Method | Flags | Events | Gap discards | start..end @ confirmation (+delay), s")
    print("--- | --- | ---: | ---: | ---: | ---")
    agreement = []
    noise_rows = []
    totals = {method: [0, 0, 0] for method in METHODS[:2]}
    for name, samples in traces():
        points_by_method = {}
        events_by_method = {}
        for method in METHODS:
            if name == "irregular timestamps" and method == "SG":
                print(f"{name} | SG | — | — | — | unavailable (irregular sampling)")
                continue
            points = list(condition(samples, method))
            events, discarded = detect(points)
            # At every source prefix, only already-available outputs may appear.
            for i, (cutoff, _) in enumerate(samples):
                prefix = list(condition(samples[:i + 1], method))
                assert prefix == [p for p in points if p.ready <= cutoff]
                assert detect(prefix)[0] == [e for e in events if e.confirmed <= cutoff]
            points_by_method[method] = points
            events_by_method[method] = events
            intervals = "; ".join(f"{e.start / SECOND:.3f}..{e.end / SECOND:.3f} @ "
                                  f"{e.confirmed / SECOND:.3f} "
                                  f"(+{(e.confirmed - e.end) / SECOND:.3f})" for e in events)
            print(f"{name} | {method} | {sum(map(flagged, points))} | {len(events)} | "
                  f"{discarded} | {intervals or '—'}")

        if name == "noisy cruise":
            valid = {m: {p.stamp: p for p in points if p.jerk is not None}
                     for m, points in points_by_method.items()}
            common = sorted(set.intersection(*(set(data) for data in valid.values())))
            for method, data in valid.items():
                rms_a = sqrt(sum(data[t].acceleration**2 for t in common) / len(common))
                rms_j = sqrt(sum(data[t].jerk**2 for t in common) / len(common))
                noise_rows.append(f"{method}: n={len(common)}, a RMS={rms_a:.4f}, j RMS={rms_j:.4f}")
        if "SG" in events_by_method:
            reference = events_by_method["SG"]
            for method in METHODS[:2]:
                events = events_by_method[method]
                matches = match(events, reference)
                for i, count in enumerate((len(matches), len(events), len(reference))):
                    totals[method][i] += count
                offsets = "; ".join(f"{(e.start - r.start) / SECOND:+.3f}/"
                                    f"{(e.end - r.end) / SECOND:+.3f}" for e, r in matches)
                agreement.append(f"{name} | {method} | {len(matches)} | "
                                 f"{ratio(len(matches), len(events))} | "
                                 f"{ratio(len(matches), len(reference))} | {offsets or '—'}")
    print("\nSG agreement | Method | Matches | Precision | Recall | Start/end offsets (s)")
    print("--- | --- | ---: | ---: | ---: | ---")
    print("\n".join(agreement))
    for method, (matched, estimated, reference) in totals.items():
        print(f"Total | {method} | {matched} | {ratio(matched, estimated)} | "
              f"{ratio(matched, reference)} | —")
    print("\nNoisy cruise common valid timestamps (SI RMS):")
    print("\n".join(noise_rows))
    print("All source-prefix causality checks passed.")


if __name__ == "__main__":
    main()
