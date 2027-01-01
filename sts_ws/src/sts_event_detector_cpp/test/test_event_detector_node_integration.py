# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the installed M2.3C adapter and the two-node path over DDS."""

from contextlib import contextmanager
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sts_interfaces.msg import BrakeEvent, EgoState

MS = 1_000_000
SECOND = 1000 * MS
PACKAGE_SHARE = Path(get_package_share_directory('sts_event_detector_cpp'))
DEVELOPMENT = PACKAGE_SHARE / 'config' / 'development.yaml'
QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                 reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def executable(package, name):
    """Resolve the installed executable."""
    return Path(get_package_prefix(package)) / 'lib' / package / name


def stamp_ns(stamp):
    """Read a normalized signed ROS Time."""
    assert 0 <= stamp.nanosec < SECOND
    return stamp.sec * SECOND + stamp.nanosec


def profile(drop_per_step=0.15, offset=0, stop=53):
    """Generate the clean M2.3B short-braking fixture with optional weaker deceleration."""
    return [(offset + i * 50 * MS, 15.0 - drop_per_step * min(max(i - 40, 0), 6))
            for i in range(stop + 1)]


def core_records(samples):
    """Use the same compiled pure core as the node, with frozen development probes."""
    stream = f'0 {len(samples)}\n' + ''.join(f'{stamp} {v!r}\n' for stamp, v in samples)
    output = subprocess.run([os.environ['BRAKING_PROBE']], input=stream, text=True,
                            capture_output=True, check=True).stdout
    return [line.split()[1:] for line in output.splitlines()]


def assert_mapping(event, fields, gap, window_ns=200 * MS, threshold=0.8):
    """Compare every field, including optional values, to a pure-core emission."""
    assert event.header.frame_id == 'base_link'
    assert [event.event_id, stamp_ns(event.start_time), stamp_ns(event.end_time),
            stamp_ns(event.header.stamp)] == list(map(int, fields[:4]))
    assert stamp_ns(event.start_time) < stamp_ns(event.end_time) < stamp_ns(event.header.stamp)
    values = [event.start_velocity_mps, event.end_velocity_mps, event.start_ema_velocity_mps,
              event.end_ema_velocity_mps, event.min_acceleration_mps2, event.min_jerk_mps3,
              event.pre_median_velocity_mps, event.post_median_velocity_mps,
              event.velocity_drop_mps]
    for actual, expected in zip(values, fields[4:-1]):
        assert actual == pytest.approx(
            0.0 if expected == 'NA' else float(expected), abs=1e-9, rel=0)
    assert event.min_jerk_valid == (fields[9] != 'NA')
    assert event.pre_median_valid == (fields[10] != 'NA')
    assert event.post_median_valid == (fields[11] != 'NA')
    assert event.drop_evidence == {'pass': BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD,
                                   'below': BrakeEvent.DROP_BELOW_THRESHOLD,
                                   'unavailable': BrakeEvent.DROP_UNAVAILABLE}[fields[-1]]
    assert event.velocity_evidence_window_ns == window_ns
    assert event.velocity_drop_threshold_mps == threshold
    assert event.closed_on_input_gap == gap


def child_environment(domain, directory):
    """Isolate ROS graph and logs and restore RoboStack interface library paths on macOS."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(directory))
    if sys.platform == 'darwin':
        interface_lib = str(Path(get_package_prefix('sts_interfaces')) / 'lib')
        env['DYLD_LIBRARY_PATH'] = os.pathsep.join(
            filter(None, [interface_lib, env.get('DYLD_LIBRARY_PATH')]))
    return env


@contextmanager
def process(command, env, log):
    """Launch a real node, capture diagnostics and reap it after assertions."""
    with log.open('w') as stream:
        child = subprocess.Popen(command, env=env, stdout=stream, stderr=subprocess.STDOUT)
        try:
            yield child
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=5)


class Probe:
    """Drive an installed node and acknowledge processing using its debug log."""

    def __init__(self, domain, log, two_nodes):
        """Create the input, ego monitor and event consumer in a dedicated context."""
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('braking_probe', context=self.context, enable_rosout=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.log = log
        self.log_start = 0
        self.two_nodes = two_nodes
        self.events = []
        self.ego = []
        self.sent_at = {}
        self.events_received_at = []
        self.ego_received_at = []
        self.publisher = self.node.create_publisher(
            Odometry if two_nodes else EgoState,
            '/vehicle/odometry' if two_nodes else '/sts/ego/state', QOS)
        self.event_sub = self.node.create_subscription(
            BrakeEvent, '/sts/events/braking', self.on_event, QOS)
        if two_nodes:
            self.ego_sub = self.node.create_subscription(
                EgoState, '/sts/ego/state', self.on_ego, QOS)

    def on_event(self, message):
        """Record receiver monotonic time before storing the event."""
        self.events_received_at.append(time.monotonic_ns())
        self.events.append(message)

    def on_ego(self, message):
        """Record receiver monotonic time before storing the intermediate observation."""
        self.ego_received_at.append(time.monotonic_ns())
        self.ego.append(message)

    def close(self):
        """Release DDS entities and context."""
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def until(self, condition, timeout=5):
        """Spin with a deadline and report captured node logs on failure."""
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, self.log.read_text()[-8000:]
            self.executor.spin_once(timeout_sec=0.01)

    def settle(self, seconds=0.12):
        """Allow delivery of any unexpected publication."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def discover(self):
        """Require both matching directions and inspect discovered node QoS."""
        self.until(lambda: self.publisher.get_subscription_count() > 0
                   and self.event_sub.get_publisher_count() == 1, 15)
        self.until(lambda: any(i.node_name == 'event_detector' for i in
                               self.node.get_subscriptions_info_by_topic('/sts/ego/state')), 15)
        if self.two_nodes:
            self.until(lambda: self.ego_sub.get_publisher_count() == 1, 15)
        endpoints = [
            next(i for i in self.node.get_subscriptions_info_by_topic('/sts/ego/state')
                 if i.node_name == 'event_detector'),
            next(i for i in self.node.get_publishers_info_by_topic('/sts/events/braking')
                 if i.node_name == 'event_detector')]
        for endpoint, depth in zip(endpoints, (100, 10)):
            qos = endpoint.qos_profile
            assert qos.reliability == ReliabilityPolicy.RELIABLE
            assert qos.durability == DurabilityPolicy.VOLATILE
            # Fast DDS on RoboStack can report UNKNOWN/0 for remote history.
            if qos.history != HistoryPolicy.UNKNOWN:
                assert qos.history == HistoryPolicy.KEEP_LAST
                assert qos.depth == depth
        if self.two_nodes:
            self.prove_links()

    def prove_links(self):
        """
        Pass a harmless sample through the whole two-node path before the first real one.

        Discovery shows which endpoints exist, but not whether the two nodes have found
        each other, and a volatile link drops everything sent before that. The ego node
        forwards a reverse speed, which the detector rejects without changing its state.
        The source times lie far before zero, so every drive still starts after a gap.
        """
        reason = 'Rejected ego state: invalid forward velocity'
        deadline = time.monotonic() + 15
        timestamp = -1000 * SECOND
        while True:
            assert time.monotonic() < deadline, self.log.read_text()[-8000:]
            timestamp += SECOND
            rejected = self.log.read_text().count(reason)
            self.publish(timestamp, -1.0)
            retry = time.monotonic() + .5
            while time.monotonic() < retry:
                self.executor.spin_once(timeout_sec=0.01)
                if (self.ego and stamp_ns(self.ego[-1].header.stamp) == timestamp
                        and self.log.read_text().count(reason) > rejected):
                    # The rejection can belong to an earlier, delayed attempt. Both links
                    # keep order, so a short wait lets this attempt arrive as well.
                    self.settle()
                    self.log_start = len(self.log.read_text())
                    self.ego.clear()
                    self.ego_received_at.clear()
                    self.sent_at.clear()
                    return

    def publish(self, timestamp, velocity):
        """Publish without blocking for acknowledgement and record the actual send time."""
        if self.two_nodes:
            msg = Odometry(child_frame_id='base_link')
            msg.header.frame_id = 'odom'
            msg.twist.twist.linear.x = velocity
        else:
            msg = EgoState(velocity_valid=True, longitudinal_velocity_mps=velocity)
            msg.header.frame_id = 'base_link'
            # Derivatives deliberately have contradictory, valid values.
            msg.longitudinal_acceleration_mps2 = 100.0
            msg.longitudinal_jerk_mps3 = 100.0
            msg.acceleration_valid = True
            msg.jerk_valid = True
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(timestamp, SECOND)
        self.sent_at[timestamp] = time.monotonic_ns()
        self.publisher.publish(msg)

    def send(self, timestamp, velocity):
        """Deliver one sample and wait for the detector to process its exact source stamp."""
        self.publish(timestamp, velocity)
        self.until(lambda: f'Accepted ego state stamp_ns={timestamp}\n' in self.log.read_text())
        if self.two_nodes:
            self.until(lambda: self.ego and stamp_ns(self.ego[-1].header.stamp) == timestamp)

    def reject(self, msg, reason):
        """Require an observable rejection, with no accepted-history acknowledgement."""
        old_count = self.log.read_text().count(reason)
        self.publisher.publish(msg)
        self.until(lambda: self.log.read_text().count(reason) == old_count + 1)

    def check_parameters(self, overrides=None):
        """Verify active values and read-only rejection through actual ROS services."""
        get = self.node.create_client(GetParameters, '/event_detector/get_parameters')
        set_params = self.node.create_client(SetParameters, '/event_detector/set_parameters')
        assert get.wait_for_service(timeout_sec=5)
        assert set_params.wait_for_service(timeout_sec=5)
        expected = {
            'ema_tau_s': .15, 'a_min_mps2': -1.3355918960530604,
            'j_min_mps3': -6.227569436108014, 'min_delta_v_mps': .8,
            'hint_max_age_s': .1, 'entry_sustain_s': .1, 'min_duration_s': .25,
            'merge_gap_s': .2, 'max_input_gap_s': .25, 'evidence_window_s': .2,
            'standstill_tolerance_mps': .1}
        expected.update(overrides or {})
        request = GetParameters.Request(names=list(expected))
        future = get.call_async(request)
        self.until(future.done)
        assert [v.double_value for v in future.result().values] == list(expected.values())
        request = SetParameters.Request(parameters=[
            Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                                      double_value=value + .01))
            for name, value in expected.items()])
        future = set_params.call_async(request)
        self.until(future.done)
        assert len(future.result().results) == len(expected)
        assert all(not result.successful for result in future.result().results)
        future = get.call_async(GetParameters.Request(names=list(expected)))
        self.until(future.done)
        assert [v.double_value for v in future.result().values] == list(expected.values())


@contextmanager
def running_probe(directory, two_nodes=False, overrides=None, debug=True):
    """Start one or both installed nodes with an explicitly selected development file."""
    domain = random.SystemRandom().randrange(1, 100)
    env = child_environment(domain, directory)
    log = directory / 'detector.log'
    command = [executable('sts_event_detector_cpp', 'event_detector_node'),
               '--ros-args', '--params-file', DEVELOPMENT]
    if debug:
        command.extend(['--log-level', 'event_detector:=debug'])
    for name, value in (overrides or {}).items():
        command.extend(['-p', f'{name}:={float(value)}'])
    with process(command, env, log) as detector:
        if two_nodes:
            ego_command = [executable('sts_ego_state_cpp', 'ego_state_node')]
            with process(ego_command, env, directory / 'ego.log') as ego:
                probe = Probe(domain, log, True)
                probe.process_ids = [ego.pid, detector.pid]
                try:
                    probe.discover()
                    yield probe
                    assert ego.poll() is None
                finally:
                    probe.close()
        else:
            probe = Probe(domain, log, False)
            probe.process_ids = [detector.pid]
            try:
                probe.discover()
                yield probe
            finally:
                probe.close()
        assert detector.poll() is None


def test_candidate_mapping_and_rejection(tmp_path, monkeypatch):
    """Verify all evidence classes, signed time, gap handling and rejection history."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    negative = profile(offset=-3 * SECOND)
    weak = profile(.125)
    gap_missing = profile(offset=4 * SECOND, stop=48) + [(6800 * MS, 0.0)]
    gap_valid = profile(offset=8 * SECOND, stop=49) + [(10800 * MS, 0.0)]
    missing_pre = [(12000 * MS + i * MS, v) for i, v in
                   [(0, 15.), (250, 14.), (350, 13.4), (450, 13.), (550, 13.),
                    (650, 13.), (750, 13.), (850, 13.), (950, 13.), (1050, 13.)]]
    samples = negative + weak + gap_missing + gap_valid + missing_pre
    expected = core_records(samples)
    assert [r[-1] for r in expected] == ['pass', 'below', 'unavailable', 'pass', 'unavailable']
    assert [int(r[3]) for r in expected] == [-350 * MS, 2650 * MS, 6800 * MS,
                                             10800 * MS, 12950 * MS]
    with running_probe(tmp_path) as probe:
        probe.check_parameters()
        for timestamp, velocity in samples:
            probe.send(timestamp, velocity)
            if timestamp == -400 * MS:  # exactly end + merge, before closure
                probe.settle()
                assert probe.events == []
                bad = EgoState(velocity_valid=True, longitudinal_velocity_mps=99.0)
                bad.header.frame_id = 'odom'
                probe.reject(bad, 'frame must be base_link')
                bad.header.frame_id = 'base_link'
                bad.header.stamp.nanosec = SECOND
                probe.reject(bad, 'malformed source timestamp')
                bad.header.stamp.sec, bad.header.stamp.nanosec = divmod(timestamp, SECOND)
                probe.reject(bad, 'source timestamp did not increase')
                bad.header.stamp.nanosec += 1
                bad.velocity_valid = False
                probe.reject(bad, 'invalid forward velocity')
                bad.velocity_valid = True
                for bad_velocity in (-1.0, float('nan'), float('inf')):
                    bad.longitudinal_velocity_mps = bad_velocity
                    probe.reject(bad, 'invalid forward velocity')
                probe.settle()
                assert probe.events == []
            count = sum(int(r[3]) <= timestamp for r in expected)
            probe.until(lambda: len(probe.events) >= count)
            assert len(probe.events) == count
        probe.settle()
        assert len(probe.events) == len(expected)
        for event, record, gap in zip(probe.events, expected, [False, False, True, True, False]):
            assert_mapping(event, record, gap)
        assert probe.events[0].header.stamp.sec == -1
        assert probe.events[0].header.stamp.nanosec == 650 * MS
        assert probe.events[2].pre_median_valid and not probe.events[2].post_median_valid
        assert not probe.events[4].pre_median_valid and probe.events[4].post_median_valid


def test_odometry_to_brake_event(tmp_path, monkeypatch):
    """Deliver the clean short brake through both actual C++ nodes."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    samples = profile()
    expected = core_records(samples)
    assert len(expected) == 1
    with running_probe(tmp_path, two_nodes=True) as probe:
        for timestamp, velocity in samples:
            probe.send(timestamp, velocity)
            if timestamp == 2600 * MS:
                probe.settle()
                assert not probe.events
        probe.until(lambda: len(probe.events) == 1)
        probe.settle()
        assert len(probe.events) == 1
        assert len(probe.ego) == len(samples)
        for msg, (timestamp, velocity) in zip(probe.ego, samples):
            assert stamp_ns(msg.header.stamp) == timestamp
            assert msg.velocity_valid and msg.longitudinal_velocity_mps == velocity
        assert_mapping(probe.events[0], expected[0], False)
        assert [stamp_ns(probe.events[0].start_time), stamp_ns(probe.events[0].end_time),
                stamp_ns(probe.events[0].header.stamp)] == [2050 * MS, 2400 * MS, 2650 * MS]


def test_signed_stops_through_odometry(tmp_path, monkeypatch):
    """Preserve measured signed rests across the two installed C++ nodes."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    offsets = (0., -.000001, -.01, -.10)
    samples = []
    for drive, rest in enumerate(offsets):
        for i in range(101):
            velocity = 10. + (rest - 10.) * max(0, i - 20) / 50. if i < 70 else rest
            samples.append((drive * 6 * SECOND + i * 50 * MS, velocity))
    expected = core_records(samples)
    assert len(expected) == len(offsets)
    with running_probe(tmp_path, two_nodes=True) as probe:
        for timestamp, velocity in samples:
            probe.send(timestamp, velocity)
        probe.until(lambda: len(probe.events) == len(offsets))
        probe.settle()
        assert len(probe.ego) == len(samples)
        assert len(probe.events) == len(offsets)
        for msg, (timestamp, velocity) in zip(probe.ego, samples):
            assert stamp_ns(msg.header.stamp) == timestamp
            assert msg.velocity_valid and msg.longitudinal_velocity_mps == velocity
        for event, record, rest in zip(probe.events, expected, offsets):
            assert_mapping(event, record, False)
            assert event.end_velocity_mps == rest
            assert event.post_median_valid and event.post_median_velocity_mps == rest
            assert event.velocity_drop_mps == pytest.approx(10. - rest, abs=1e-9, rel=0)


@pytest.mark.parametrize('tolerance', [0., .1])
def test_inclusive_standstill_limit(tmp_path, monkeypatch, tolerance):
    """Reject the adjacent lower double and accept a retry at the inclusive boundary."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    config = {'standstill_tolerance_mps': tolerance}
    with running_probe(tmp_path, overrides=config) as probe:
        probe.check_parameters(config)
        probe.send(0, 0.)
        bad = EgoState(velocity_valid=True,
                       longitudinal_velocity_mps=math.nextafter(-tolerance, -math.inf))
        bad.header.frame_id = 'base_link'
        bad.header.stamp.nanosec = 50 * MS
        probe.reject(bad, 'invalid forward velocity')
        probe.send(50 * MS, -tolerance)
        probe.settle()
        assert not probe.events


def test_unrepresentable_signed_drop(tmp_path, monkeypatch):
    """Preserve both raw medians and signal unavailable drop without rejecting closure."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    config = {'ema_tau_s': 1e-12, 'standstill_tolerance_mps': 1e308,
              'merge_gap_s': 1., 'max_input_gap_s': 1.5, 'evidence_window_s': 1.}
    with running_probe(tmp_path, overrides=config) as probe:
        velocities = [1e308, 1e308, 5e307, 0., -5e307, -1e308, -1e308, -1e308, -1e308]
        for i, velocity in enumerate(velocities):
            probe.send(i * SECOND, velocity)
        probe.until(lambda: len(probe.events) == 1)
        probe.settle()
        assert len(probe.events) == 1
        event = probe.events[0]
        assert event.pre_median_valid and event.pre_median_velocity_mps == 1e308
        assert event.post_median_valid and event.post_median_velocity_mps == -1e308
        assert event.drop_evidence == BrakeEvent.DROP_UNAVAILABLE
        assert event.velocity_drop_mps == 0.
        assert stamp_ns(event.header.stamp) == 8 * SECOND
        log = probe.log.read_text()
        assert log.count('Braking evidence unavailable: non-finite velocity drop') == 1
        assert 'Rejected ego state:' not in log


@pytest.mark.parametrize('override', [
    None, 'ema_tau_s:=0.0', 'a_min_mps2:=1.0', 'j_min_mps3:=.nan',
    'min_delta_v_mps:=-1.0', 'hint_max_age_s:=-0.1', 'entry_sustain_s:=0.0',
    'min_duration_s:=0.0000000001', 'merge_gap_s:=0.0', 'max_input_gap_s:=.inf',
    'evidence_window_s:=0.2000000001', 'hint_max_age_s:=10000000000.0',
    'ema_tau_s:=1', 'evidence_window_s:=0.0',
    'standstill_tolerance_mps:=-0.01', 'standstill_tolerance_mps:=.nan',
    'standstill_tolerance_mps:=.inf', 'standstill_tolerance_mps:=-.inf',
    'standstill_tolerance_mps:=0', 'missing_tolerance',
])
def test_invalid_config(tmp_path, override):
    """Startup rejects missing, incompatible, wrong-type and unsafe probes."""
    env = child_environment(random.SystemRandom().randrange(1, 100), tmp_path)
    command = [executable('sts_event_detector_cpp', 'event_detector_node'), '--ros-args']
    if override == 'missing_tolerance':
        legacy = tmp_path / 'legacy.yaml'
        legacy.write_text(''.join(line for line in DEVELOPMENT.read_text().splitlines(True)
                                  if 'standstill_tolerance_mps:' not in line))
        command.extend(['--params-file', legacy])
    elif override is not None:
        command.extend(['--params-file', DEVELOPMENT, '-p', override])
    result = subprocess.run(command, env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 1, result.stderr
    assert 'Event detector failed' in result.stderr
