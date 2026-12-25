# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""M2.3D frozen fixtures and installed-node acceptance checks."""

import os
import re
import subprocess
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sts_interfaces.msg import BrakeEvent, EgoState
from test_event_detector_node_integration import (
    assert_mapping, MS, profile, QOS, running_probe, SECOND)


PARAMETERS = {
    'ema_tau_s': .15, 'a_min_mps2': -1.3355918960530604,
    'j_min_mps3': -6.227569436108014, 'min_delta_v_mps': .8,
    'hint_max_age_s': .1, 'entry_sustain_s': .1, 'min_duration_s': .25,
    'merge_gap_s': .2, 'max_input_gap_s': .25, 'evidence_window_s': .2,
    'standstill_tolerance_mps': .1}
BOUNDARY = {'ema_tau_s': 1e-12}
MOTION = [(1000, 1600, -3.0), (2000, 3000, 1.8), (3500, 3800, -2.5),
          (4500, 5250, 1.0), (6000, 6800, -2.8), (7500, 8300, 2.8)]
LABELS = [(start * MS, end * MS) for start, end, acceleration in MOTION if acceleration < 0]
COMMON = [(0, 10.), (100, 9.5), (200, 9.), (350, 9.), (450, 9.), (600, 9.)]


def units(samples):
    """Convert millisecond fixture timestamps to integer ns."""
    return [(t * MS, v) for t, v in samples]


def motion(steps):
    """Integrate the frozen motion for a cyclic grid of source intervals in ms."""
    samples = []
    stamp = 0
    index = 0
    while stamp <= 10000:
        velocity = 15. + sum(a * max(0, min(stamp, end) - start) / 1000
                             for start, end, a in MOTION)
        samples.append((stamp * MS, velocity))
        stamp += steps[index % len(steps)]
        index += 1
    assert samples[-1][0] == 10 * SECOND
    return samples


def oracle(samples, overrides=None):
    """Return compiled core events and telemetry for exactly these accepted samples."""
    config = dict(PARAMETERS)
    config.update(overrides or {})
    values = list(config.values())
    arguments = [str(x) for x in values[:4]] + [str(round(x * SECOND)) for x in values[4:10]]
    arguments.append(str(config['standstill_tolerance_mps']))
    stream = f'0 {len(samples)}\n' + ''.join(f'{stamp} {v!r}\n' for stamp, v in samples)
    result = subprocess.run([os.environ['BRAKING_PROBE'], '--oracle-config', *arguments],
                            input=stream, text=True, capture_output=True, check=True)
    records = [line.split()[1:] for line in result.stdout.splitlines()]
    counters = dict(zip(('accepted', 'gaps', 'discarded_active', 'capacity_losses',
                         'peak_buffered', 'emitted'), map(int, result.stderr.split())))
    assert counters['accepted'] == len(samples) and counters['emitted'] == len(records)
    return records, counters


def accepted_stamps(log):
    """Extract ordered accepted stamp acknowledgements from detector debug output."""
    return [int(value) for value in re.findall(r'Accepted ego state stamp_ns=(-?\d+)\n', log)]


def compare_events(events, records, samples, overrides=None):
    """Verify all candidate fields and derive exact gap flags from accepted stamps."""
    config = dict(PARAMETERS)
    config.update(overrides or {})
    gaps = {t for (prev, _), (t, _) in zip(samples, samples[1:])
            if t - prev > round(config['max_input_gap_s'] * SECOND)}
    assert len(events) == len(records)
    for event, record in zip(events, records):
        assert_mapping(event, record, int(record[3]) in gaps,
                       round(config['evidence_window_s'] * SECOND), config['min_delta_v_mps'])


def finish(probe, samples, records, counters, overrides=None):
    """Check all event fields and observed telemetry against the oracle."""
    probe.until(lambda: len(probe.events) >= len(records))
    probe.settle()
    compare_events(probe.events, records, samples, overrides)
    log = probe.log.read_text()
    assert accepted_stamps(log) == [t for t, _ in samples]
    assert log.count('Reset braking detector: source sample gap') == counters['gaps']
    assert log.count('Discarded active braking candidate on gap') == counters['discarded_active']
    assert log.count('Braking detector evidence capacity loss') == counters['capacity_losses']


def drive(probe, samples, records, pause_at=(), pacing=0):
    """Acknowledge every sample, assert expected count at every step and during pauses."""
    for stamp, velocity in samples:
        probe.send(stamp, velocity)
        count = sum(int(record[3]) <= stamp for record in records)
        probe.until(lambda: len(probe.events) >= count)
        assert len(probe.events) == count
        if stamp in pause_at:
            probe.settle(.35)
            assert len(probe.events) == count
        elif pacing:
            probe.settle(pacing)


@pytest.mark.parametrize('arrival', ['lockstep', 'paced', 'uneven'])
def test_arrival_invariance(tmp_path, monkeypatch, arrival):
    """Hold the irregular source sequence fixed while varying wall-time arrival."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = (motion([40, 60, 45, 55]) + profile(offset=11 * SECOND, stop=48)
               + [(13800 * MS, 14.1)])
    records, counters = oracle(samples)
    assert len(records) >= 3 and any(r[-1] == 'below' for r in records)
    assert int(records[-1][3]) == 13800 * MS
    pause_at = [1200 * MS, 1800 * MS, 13400 * MS] if arrival == 'uneven' else []
    with running_probe(tmp_path) as probe:
        drive(probe, samples, records, pause_at, .015 if arrival == 'paced' else 0)
        finish(probe, samples, records, counters)


@pytest.mark.parametrize('delta', [0, 1])
def test_gap_boundary(tmp_path, monkeypatch, delta):
    """Exercise exact 250 ms and +1 ns with known duration-qualified recovery."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = [(0, 10.)] + [(t * MS + delta, v) for t, v in
                            [(250, 9.), (350, 8.), (500, 8.), (600, 8.), (750, 8.)]]
    records, counters = oracle(samples, BOUNDARY)
    assert counters['gaps'] == delta
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records)
        finish(probe, samples, records, counters, BOUNDARY)


@pytest.mark.parametrize('phase,prefix', [
    ('hint', [(-100, 10.), (0, 10.), (100, 9.9)]),
    ('tentative', COMMON[:2]), ('running', COMMON[:3])])
def test_gap_discards_incomplete(tmp_path, monkeypatch, phase, prefix):
    """Gap resets Hint/Tentative/Running and preserves the next complete episode."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    offset = prefix[-1][0] + 300
    samples = units(prefix + [(offset + t, v) for t, v in COMMON])
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 1 and counters['gaps'] == 1
    assert counters['discarded_active'] == (phase == 'running')
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records)
        finish(probe, samples, records, counters, BOUNDARY)


def test_pending_on_gap(tmp_path, monkeypatch):
    """Pending candidate closes using only earlier segment observations."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = units(COMMON[:4] + [(700, 0.)])
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 1 and records[0][-1] == 'unavailable'
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records, [350 * MS])
        finish(probe, samples, records, counters, BOUNDARY)
        assert probe.events[0].closed_on_input_gap and not probe.events[0].post_median_valid


@pytest.mark.parametrize('delta', [0, 1])
def test_merge_boundary(tmp_path, monkeypatch, delta):
    """Merge inclusive equality and separate runs on the first ns beyond it."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    tail = [(550, 8.), (650, 7.), (850, 7.), (950, 7.), (1100, 7.)]
    samples = units(COMMON[:5]) + [(t * MS + delta, v) for t, v in tail]
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 1 + delta
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records)
        finish(probe, samples, records, counters, BOUNDARY)


def test_rejections_pauses_and_restart(tmp_path, monkeypatch):
    """Reject at each active state, wait on wall time, then restart a rewound run."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = units(COMMON)
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 1
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        for stamp, velocity in samples:
            probe.send(stamp, velocity)
            if stamp in (0, 100 * MS, 200 * MS, 350 * MS):
                bad = EgoState(velocity_valid=True, longitudinal_velocity_mps=99.)
                bad.header.frame_id = 'base_link'
                for bad_stamp in (stamp, stamp - 1):
                    bad.header.stamp.sec, bad.header.stamp.nanosec = divmod(bad_stamp, SECOND)
                    probe.reject(bad, 'source timestamp did not increase')
                bad.header.stamp.nanosec = SECOND
                probe.reject(bad, 'malformed source timestamp')
                probe.settle(.35 if stamp >= 200 * MS else .02)
                assert not probe.events
        finish(probe, samples, records, counters, BOUNDARY)
        assert probe.log.read_text().count('Rejected ego state:') == 12
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records)
        finish(probe, samples, records, counters, BOUNDARY)
        assert probe.events[0].event_id == 1


def test_nondefault_configuration(tmp_path, monkeypatch):
    """Apply non-default conditioning, threshold and evidence window on the wire."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    config = dict(BOUNDARY, min_delta_v_mps=1.1, evidence_window_s=.15)
    samples = units(COMMON)
    records, counters = oracle(samples, config)
    assert len(records) == 1 and records[0][-1] == 'below'
    with running_probe(tmp_path, overrides=config) as probe:
        probe.check_parameters(config)
        drive(probe, samples, records)
        finish(probe, samples, records, counters, config)


def test_capacity_and_recovery(tmp_path, monkeypatch):
    """Verify capacity warnings, missing evidence and subsequent complete evidence."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = ([(i, 10.) for i in range(300)] + units(COMMON[1:])
               + units([(800 + t, v) for t, v in COMMON]))
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 2 and counters['peak_buffered'] == 256
    assert counters['capacity_losses'] > 0
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples, records)
        finish(probe, samples, records, counters, BOUNDARY)
        assert not probe.events[0].pre_median_valid
        assert probe.events[1].drop_evidence == BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD


def test_late_join_and_paused_subscriber(tmp_path, monkeypatch):
    """Verify volatile late join and characterize a paused depth-ten subscriber."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = units([(1000 * i + t, v) for i in range(15) for t, v in COMMON])
    records, counters = oracle(samples, BOUNDARY)
    assert len(records) == 15
    with running_probe(tmp_path, overrides=BOUNDARY) as probe:
        drive(probe, samples[:6], records)
        received = []
        subscriber = rclpy.create_node('late_brake_consumer', context=probe.context,
                                       enable_rosout=False)
        executor = SingleThreadedExecutor(context=probe.context)
        executor.add_node(subscriber)
        subscription = subscriber.create_subscription(
            BrakeEvent, '/sts/events/braking', received.append, QOS)
        try:
            probe.until(lambda: subscription.get_publisher_count() == 1, 15)
            deadline = time.monotonic() + .2
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
            assert not received
            drive(probe, samples[6:12], records)
            deadline = time.monotonic() + 5
            while not received:
                assert time.monotonic() < deadline
                executor.spin_once(timeout_sec=.01)
            assert [event.event_id for event in received] == [2]
            drive(probe, samples[12:], records)
            finish(probe, samples, records, counters, BOUNDARY)
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
            ids = [event.event_id for event in received]
            assert ids == sorted(set(ids)) and all(2 <= ident <= 15 for ident in ids)
            for event in received:
                assert event == probe.events[event.event_id - 1]
            print(f'Late observer received ID 2, paused backlog IDs {ids[1:]}; primary 1–15')
        finally:
            executor.shutdown()
            subscriber.destroy_node()
