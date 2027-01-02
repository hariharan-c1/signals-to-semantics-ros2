# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the installed M2.4B window node over DDS against the pure core."""

from contextlib import contextmanager
import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from m2_4a_verify import Config, random_case, run
from nav_msgs.msg import Odometry
import pytest
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sts_interfaces.msg import BrakeEvent, EgoState, ScenarioWindow
from sts_interfaces.srv import FinishInput

MS = 1_000_000
SECOND = 1000 * MS
CLOSURES = {'Ready': ScenarioWindow.CLOSURE_READY,
            'CapacityLimit': ScenarioWindow.CLOSURE_CAPACITY_LIMIT,
            'EndOfInput': ScenarioWindow.CLOSURE_END_OF_INPUT}
DEVELOPMENT = {'pre_context_s': 2.0, 'post_context_s': 2.0, 'retention_s': 30.0,
               'max_input_gap_s': 0.25, 'max_history_samples': 4096,
               'max_window_samples': 4096, 'max_pending_windows': 16}


def config_file(package):
    """Return the installed development parameters of a package."""
    return Path(get_package_share_directory(package)) / 'config' / 'development.yaml'


def executable(package, name):
    """Resolve the installed executable."""
    return Path(get_package_prefix(package)) / 'lib' / package / name


def qos(depth, durability=DurabilityPolicy.VOLATILE):
    """Build a reliable profile."""
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.RELIABLE, durability=durability)


def stamp_ns(stamp):
    """Read a normalized signed ROS Time."""
    assert 0 <= stamp.nanosec < SECOND
    return stamp.sec * SECOND + stamp.nanosec


def set_stamp(stamp, timestamp):
    """Write signed nanoseconds into a ROS Time."""
    stamp.sec, stamp.nanosec = divmod(timestamp, SECOND)


def ego(timestamp, velocity=15.0, acceleration=None, jerk=None):
    """Build an ego state. An absent derivative is sent as an invalid placeholder."""
    msg = EgoState(velocity_valid=True, longitudinal_velocity_mps=velocity,
                   acceleration_valid=acceleration is not None, jerk_valid=jerk is not None,
                   longitudinal_acceleration_mps2=acceleration or 0.0,
                   longitudinal_jerk_mps3=jerk or 0.0)
    msg.header.frame_id = 'base_link'
    set_stamp(msg.header.stamp, timestamp)
    return msg


def brake(number, start, end, confirmed, evidence=BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD):
    """Build an event in which every field has its own value."""
    msg = BrakeEvent(
        event_id=number, start_velocity_mps=15.1, end_velocity_mps=14.2,
        start_ema_velocity_mps=15.3, end_ema_velocity_mps=14.4, min_acceleration_mps2=-3.5,
        min_jerk_mps3=-9.6, min_jerk_valid=True, pre_median_velocity_mps=15.7,
        pre_median_valid=True, post_median_velocity_mps=14.8, post_median_valid=False,
        velocity_drop_mps=0.9, drop_evidence=evidence, velocity_evidence_window_ns=200 * MS,
        velocity_drop_threshold_mps=0.81, closed_on_input_gap=True)
    msg.header.frame_id = 'base_link'
    for stamp, value in ((msg.start_time, start), (msg.end_time, end),
                         (msg.header.stamp, confirmed)):
        set_stamp(stamp, value)
    return msg


def short_brake(number, offset=0, **kwargs):
    """Build the event of the M2.4A worked example at another source time."""
    return brake(number, offset + 2050 * MS, offset + 2400 * MS, offset + 2650 * MS, **kwargs)


def environment(domain, directory):
    """Isolate ROS graph and logs and restore RoboStack interface library paths on macOS."""
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(directory))
    if sys.platform == 'darwin':
        interface_lib = str(Path(get_package_prefix('sts_interfaces')) / 'lib')
        env['DYLD_LIBRARY_PATH'] = os.pathsep.join(
            filter(None, [interface_lib, env.get('DYLD_LIBRARY_PATH')]))
    return env


class Child:
    """Run one installed node and follow its log."""

    def __init__(self, package, name, domain, log, arguments=()):
        """Start the node with its output in a file."""
        self.log = log
        with log.open('w') as stream:
            self.process = subprocess.Popen(
                [executable(package, name), '--ros-args', *arguments],
                env=environment(domain, log.parent), stdout=stream, stderr=subprocess.STDOUT)

    def text(self):
        """Read everything logged so far."""
        return self.log.read_text()

    def count(self, text):
        """Count occurrences in the log."""
        return self.text().count(text)

    def stop(self, number=signal.SIGTERM):
        """Stop the node, also when it is paused, and return its exit code."""
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGCONT)
            self.process.send_signal(number)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        return self.process.returncode


class Probe:
    """Drive the window node and wait until it has processed each input."""

    def __init__(self, domain, node):
        """Create both inputs, the window consumer and the finish client."""
        self.window_node = node
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain,
                   signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('window_probe', context=self.context, enable_rosout=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.windows = []
        self.received_ns = []

        def observe(window):
            """Timestamp the callback before inspecting the payload."""
            self.received_ns.append(time.monotonic_ns())
            self.windows.append(window)

        self.window_sub = self.node.create_subscription(
            ScenarioWindow, '/sts/scenario/window', observe, qos(16))
        self.client = self.node.create_client(FinishInput, '/window_manager/finish')

    def drive_inputs(self):
        """Take the place of the ego and detector nodes, and prove both links."""
        self.ego_pub = self.node.create_publisher(EgoState, '/sts/ego/state', qos(10))
        self.event_pub = self.node.create_publisher(BrakeEvent, '/sts/events/braking', qos(10))
        self.until(lambda: self.ego_pub.get_subscription_count() == 1
                   and self.event_pub.get_subscription_count() == 1, 15)
        # Discovery does not show that the node can hear us. Rejected input does, and it
        # leaves the core unchanged.
        for publisher, message, reason in (
                (self.ego_pub, EgoState(), 'Rejected ego state: frame'),
                (self.event_pub, BrakeEvent(), 'Rejected braking event: frame')):
            deadline = time.monotonic() + 15
            while not self.window_node.count(reason):
                assert time.monotonic() < deadline, self.window_node.text()[-8000:]
                publisher.publish(message)
                self.settle(0.2)
        self.settle()

    def connect(self):
        """Wait for the window publication and the service."""
        self.until(lambda: self.window_sub.get_publisher_count() == 1, 15)
        assert self.client.wait_for_service(timeout_sec=15)

    def close(self):
        """Release DDS entities and context."""
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)

    def until(self, condition, timeout=5):
        """Spin with a deadline and report the node log on failure."""
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, self.window_node.text()[-8000:]
            self.executor.spin_once(timeout_sec=0.002)

    def settle(self, seconds=0.15):
        """Allow delivery of any unexpected publication."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def send(self, message):
        """Deliver one input and wait until the node has accepted or rejected it."""
        is_ego = isinstance(message, EgoState)
        kind = 'ego state' if is_ego else 'braking event'
        node = self.window_node
        before = node.count(f'Accepted {kind}'), node.count(f'Rejected {kind}')
        (self.ego_pub if is_ego else self.event_pub).publish(message)
        self.until(lambda: node.count(f'Accepted {kind}') + node.count(f'Rejected {kind}') >
                   sum(before))
        after = node.count(f'Accepted {kind}'), node.count(f'Rejected {kind}')
        assert sum(after) == sum(before) + 1
        return after[0] > before[0]

    def accept(self, *messages):
        """Require acceptance of every message."""
        for message in messages:
            assert self.send(message), self.window_node.text()[-2000:]

    def reject(self, message, reason):
        """Require one rejection with this reason."""
        before = self.window_node.count(reason)
        assert not self.send(message)
        assert self.window_node.count(reason) == before + 1

    def call(self, client, request):
        """Call a service and return its response."""
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def finish(self, last_ego=0, last_event=0):
        """Send one finish request."""
        request = FinishInput.Request(last_event_id=last_event)
        set_stamp(request.last_ego_stamp, last_ego)
        return self.call(self.client, request)

    def wait_windows(self, count):
        """Require exactly this many windows, numbered without gaps."""
        self.until(lambda: len(self.windows) >= count)
        self.settle()
        assert [w.window_id for w in self.windows] == list(range(1, count + 1))


@contextmanager
def window_node(directory, overrides=None, inputs=True):
    """Start the installed node with development values and optional overrides."""
    domain = random.SystemRandom().randrange(1, 100)
    arguments = ['--params-file', config_file('sts_window_manager_cpp'),
                 '--log-level', 'window_manager:=debug']
    for name, value in (overrides or {}).items():
        arguments += ['-p', f'{name}:={value!r}']
    node = Child('sts_window_manager_cpp', 'window_manager_node', domain,
                 directory / 'window.log', arguments)
    try:
        probe = Probe(domain, node)
        probe.domain = domain
        try:
            probe.connect()
            if inputs:
                probe.drive_inputs()
            yield probe
        finally:
            probe.close()
    finally:
        node.stop()


@pytest.fixture(autouse=True)
def ros_logs(tmp_path, monkeypatch):
    """Keep the logs of the probe inside the test directory."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))


def core_windows(config, calls):
    """Run the pure core on the same calls."""
    return run(os.environ['WINDOW_PROBE'], [(config, calls)])[0][0]


def to_message(call):
    """Turn one core call into the matching input message."""
    kind, *data = call
    return ego(*data) if kind == 's' else brake(*data)


def assert_windows(messages, expected, events, max_gap):
    """Compare every field of every window with the pure core and the sent events."""
    assert len(messages) == len(expected)
    for index, (message, window) in enumerate(zip(messages, expected)):
        assert message.header.frame_id == 'base_link'
        assert stamp_ns(message.header.stamp) == window.decision
        assert message.window_id == index + 1
        assert message.event.event_id == window.number
        # Confirmation times are unique among accepted events, also after a restart.
        assert message.event == events[stamp_ns(message.event.header.stamp)]
        assert stamp_ns(message.requested_start_time) == window.start
        assert stamp_ns(message.requested_end_time) == window.end
        assert message.closure == CLOSURES[window.reason]
        assert (message.start_covered, message.end_covered, message.gap_observed,
                message.truncated, message.complete) == (
            window.start_covered, window.end_covered, window.gap, window.truncated,
            window.complete)
        assert message.max_input_gap_ns == max_gap
        assert message.ego_states == [ego(*sample) for sample in window.samples]


def test_worked_example(tmp_path):
    """Deliver the M2.4A example with every field, declared QoS and fixed parameters."""
    calls = [('s', i * 50 * MS, 15.0 - i / 100, -0.2 if i > 1 else None, 0.5 if i > 2 else None)
             for i in range(89)]
    calls.insert(54, ('e', 1, 2050 * MS, 2400 * MS, 2650 * MS))
    with window_node(tmp_path) as probe:
        for call in calls[:-1]:
            probe.accept(to_message(call))
        probe.settle()
        assert not probe.windows  # Source time 4.35 s is still inside the window.
        probe.accept(to_message(calls[-1]))
        probe.wait_windows(1)
        assert_windows(probe.windows, core_windows(Config(), calls),
                       {2650 * MS: short_brake(1)}, 250 * MS)
        window = probe.windows[0]
        assert window.complete and window.closure == ScenarioWindow.CLOSURE_READY
        assert len(window.ego_states) == 88
        assert stamp_ns(window.header.stamp) == 4400 * MS
        log = probe.window_node.text()
        assert 'Window 1 for event 1: ready, complete, 88 samples' in log
        assert 'Lost' not in log and 'restarted' not in log and 'Missed' not in log
        check_qos(probe)
        check_parameters(probe)


def check_qos(probe):
    """Inspect the discovered endpoints of the node."""
    volatile, transient = DurabilityPolicy.VOLATILE, DurabilityPolicy.TRANSIENT_LOCAL
    for infos, depth, durability in (
            (probe.node.get_subscriptions_info_by_topic('/sts/ego/state'), 100, volatile),
            (probe.node.get_subscriptions_info_by_topic('/sts/events/braking'), 10, volatile),
            (probe.node.get_publishers_info_by_topic('/sts/scenario/window'), 16, transient)):
        profile, = [i.qos_profile for i in infos if i.node_name == 'window_manager']
        assert profile.reliability == ReliabilityPolicy.RELIABLE
        assert profile.durability == durability
        # Fast DDS on RoboStack can report UNKNOWN/0 for remote history.
        if profile.history != HistoryPolicy.UNKNOWN:
            assert (profile.history, profile.depth) == (HistoryPolicy.KEEP_LAST, depth)


def check_parameters(probe):
    """Read the active values and require that none can be changed."""
    get = probe.node.create_client(GetParameters, '/window_manager/get_parameters')
    change = probe.node.create_client(SetParameters, '/window_manager/set_parameters')
    assert get.wait_for_service(timeout_sec=5) and change.wait_for_service(timeout_sec=5)

    def values():
        response = probe.call(get, GetParameters.Request(names=list(DEVELOPMENT)))
        return [v.double_value if v.type == ParameterType.PARAMETER_DOUBLE else v.integer_value
                for v in response.values]

    assert values() == list(DEVELOPMENT.values())
    request = SetParameters.Request()
    for name, value in DEVELOPMENT.items():
        new = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value + 1.0) \
            if isinstance(value, float) else \
            ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value - 1)
        request.parameters.append(Parameter(name=name, value=new))
    results = probe.call(change, request).results
    assert len(results) == len(DEVELOPMENT) and not any(r.successful for r in results)
    assert values() == list(DEVELOPMENT.values())


def test_partial_reasons_and_evidence(tmp_path):
    """Show each reason alone, with every evidence class passed on unchanged."""
    evidence = (BrakeEvent.DROP_UNAVAILABLE, BrakeEvent.DROP_BELOW_THRESHOLD,
                BrakeEvent.DROP_AT_OR_ABOVE_THRESHOLD)
    events = [short_brake(i + 1, i * 6 * SECOND, evidence=evidence[i % 3]) for i in range(4)]
    with window_node(tmp_path, {'max_window_samples': 88}) as probe:
        for ms in range(1000, 21501, 50):  # The first window lacks its first second.
            if 7000 < ms < 7400:
                continue  # A gap inside the second window.
            probe.accept(ego(ms * MS))
            if ms == 13000:
                probe.accept(ego(ms * MS + 1))  # One sample too many for the third window.
            if ms % 6000 == 2650:
                probe.accept(events[ms // 6000])
        reply = probe.finish(21500 * MS, 4)  # The fourth window lacks its end.
        assert reply.finished and reply.last_window_id == 4
        probe.wait_windows(4)
        flags = [(w.start_covered, w.end_covered, w.gap_observed, w.truncated)
                 for w in probe.windows]
        assert flags == [(False, True, False, False), (True, True, True, False),
                         (True, True, False, True), (True, False, False, False)]
        assert not any(w.complete for w in probe.windows)
        assert [w.closure for w in probe.windows] == [0, 0, 0, 2]
        assert [w.event for w in probe.windows] == events


# These sequences finish only after an accepted sample, as the node requires. Together they
# contain every closure, detector restarts, skipped IDs and each kind of rejected input.
SEEDS = (48, 60, 68, 110, 131, 288)


def random_messages(seed):
    """Return a random M2.4A sequence that is expressed in milliseconds."""
    config, calls = random_case(seed)
    assert all(value % MS == 0 for value in config[:4])
    return config, calls


@pytest.mark.parametrize('seed', SEEDS)
def test_random_sequences_match_core(tmp_path, seed):
    """Send a random sequence, with rejected input, through the node and the pure core."""
    config, calls = random_messages(seed)
    names = list(DEVELOPMENT)
    overrides = {name: value / SECOND for name, value in zip(names[:4], config[:4])}
    overrides.update(zip(names[4:], config[4:]))
    expected = core_windows(config, calls)
    events = {}
    with window_node(tmp_path, overrides) as probe:
        last_ego, last_event = None, 0
        for call in calls:
            if call[0] == 'f':
                assert probe.finish(last_ego, last_event).finished
            elif probe.send(to_message(call)):
                if call[0] == 's':
                    last_ego = call[1]
                else:
                    last_event = call[1]
                    events[call[4]] = to_message(call)
        probe.wait_windows(len(expected))
        assert_windows(probe.windows, expected, events, config.gap)
        assert 'Lost' not in probe.window_node.text()


def test_rejected_input_changes_nothing(tmp_path):
    """Reject malformed input with its reason, and keep an unaffected window."""
    with window_node(tmp_path) as probe:
        for ms in range(0, 4401, 50):
            probe.accept(ego(ms * MS))
            if ms != 2650:
                continue
            probe.accept(short_brake(1))
            bad = ego(2660 * MS)
            bad.header.stamp.nanosec = SECOND
            probe.reject(bad, 'ego state: malformed source timestamp')
            bad = ego(2660 * MS)
            bad.velocity_valid = False
            probe.reject(bad, 'ego state: velocity is not valid')
            for values in ((float('nan'),), (1.0, float('inf')), (1.0, 1.0, float('nan'))):
                probe.reject(ego(2660 * MS, *values), 'ego state: valid value is not finite')
            probe.reject(ego(ms * MS), 'ego state: source timestamp did not increase')
            for field in ('start_time', 'end_time'):
                bad = short_brake(2, SECOND)
                getattr(bad, field).nanosec = SECOND
                probe.reject(bad, 'braking event: malformed source timestamp')
            for values in ((0, 1, 2, 3), (2, 2, 2, 3), (2, 1, 3, 3)):
                probe.reject(brake(values[0], *(v * SECOND for v in values[1:])),
                             'braking event: invalid ID, time order or interval')
            limit = 2**31 * SECOND
            for times in ((-limit, 0, 3 * SECOND), (0, limit - 2 * SECOND, limit - 1)):
                probe.reject(brake(2, *times), 'requested interval exceeds ROS time')
            probe.reject(short_brake(1), 'confirmation time did not increase')
            probe.reject(short_brake(2, -SECOND), 'confirmation time did not increase')
        probe.wait_windows(1)
        assert probe.windows[0].complete and len(probe.windows[0].ego_states) == 88
        # Invalid derivatives with a non-finite placeholder are not used.
        odd = ego(4450 * MS)
        odd.longitudinal_acceleration_mps2 = float('nan')
        probe.accept(odd)


@pytest.mark.parametrize('huge', [{'pre_context_s': 9e9, 'retention_s': 9e9},
                                  {'post_context_s': 9e9}])
def test_huge_context_does_not_overflow(tmp_path, huge):
    """Reject an event whose context cannot be expressed, even near the integer limits."""
    with window_node(tmp_path, huge) as probe:
        for offset in (-2000000000 * SECOND, 0, 2000000000 * SECOND):
            probe.reject(short_brake(1, offset), 'requested interval exceeds ROS time')
        probe.settle()
        assert not probe.windows


def test_finish_protocol(tmp_path):
    """Finish only on agreement, exactly once, and reject what comes later."""
    with window_node(tmp_path) as probe:
        reply = probe.finish()
        assert not reply.finished and stamp_ns(reply.last_ego_stamp) == 0
        for ms in range(0, 2701, 50):
            probe.accept(ego(ms * MS))
        probe.accept(short_brake(1))
        for request in ((0, 0), (2700 * MS, 0), (2650 * MS, 1), (2700 * MS, 2)):
            reply = probe.finish(*request)
            assert not reply.finished
            assert (stamp_ns(reply.last_ego_stamp), reply.last_event_id,
                    reply.last_window_id) == (2700 * MS, 1, 0)
        probe.settle()
        assert not probe.windows
        for request in ((2700 * MS, 1), (2700 * MS, 1), (0, 0)):
            reply = probe.finish(*request)
            assert reply.finished
            assert (stamp_ns(reply.last_ego_stamp), reply.last_event_id,
                    reply.last_window_id) == (2700 * MS, 1, 1)
        probe.reject(ego(2750 * MS), 'ego state: input is finished')
        probe.reject(short_brake(2, SECOND), 'braking event: input is finished')
        probe.wait_windows(1)
        window = probe.windows[0]
        assert window.closure == ScenarioWindow.CLOSURE_END_OF_INPUT
        assert not window.complete and not window.end_covered
        assert probe.window_node.count('Input finished after 1 windows') == 1


def test_burst_and_late_consumers(tmp_path):
    """Finish 16 open windows at once for a busy, a late and a late volatile consumer."""
    with window_node(tmp_path) as probe:
        for ms in range(0, 4201, 50):
            probe.accept(ego(ms * MS))
        for i in range(16):
            probe.accept(short_brake(i + 1, i * 100 * MS))
        # The request is sent without spinning, so this consumer is busy during the burst.
        request = FinishInput.Request(last_event_id=16)
        set_stamp(request.last_ego_stamp, 4200 * MS)
        future = probe.client.call_async(request)
        time.sleep(1.0)
        probe.until(future.done)
        assert future.result().finished and future.result().last_window_id == 16
        probe.wait_windows(16)
        assert [w.event.event_id for w in probe.windows] == list(range(1, 17))
        late, volatile = [], []
        subscriptions = [
            probe.node.create_subscription(ScenarioWindow, '/sts/scenario/window',
                                           late.append, qos(16, DurabilityPolicy.TRANSIENT_LOCAL)),
            probe.node.create_subscription(ScenarioWindow, '/sts/scenario/window',
                                           volatile.append, qos(16))]
        probe.until(lambda: len(late) == 16)
        assert all(s.get_publisher_count() == 1 for s in subscriptions)
        probe.settle(0.5)
        assert late == probe.windows and not volatile


def test_pause_and_reported_loss(tmp_path):
    """Lose nothing in a 1 s pause at 100 Hz, and count a loss that is forced."""
    with window_node(tmp_path) as probe:
        node = probe.window_node
        for ms in range(0, 2651, 10):
            probe.accept(ego(ms * MS))
        probe.accept(short_brake(1))
        node.process.send_signal(signal.SIGSTOP)
        # Exactly the 100 samples that the queue can hold.
        for ms in range(2660, 3651, 10):
            probe.ego_pub.publish(ego(ms * MS))
            time.sleep(0.01)
        node.process.send_signal(signal.SIGCONT)
        probe.until(lambda: f'stamp_ns={3650 * MS}\n' in node.text())
        for ms in range(3660, 4401, 10):
            probe.accept(ego(ms * MS))
        probe.wait_windows(1)
        assert probe.windows[0].complete and len(probe.windows[0].ego_states) == 436
        assert 'Lost' not in node.text()

        # The node also catches up with a longer pause. Only a burst that overflows the
        # network buffer of the operating system loses samples for certain.
        accepted, burst = node.count('Accepted ego state'), 20000
        node.process.send_signal(signal.SIGSTOP)
        for i in range(burst):
            probe.ego_pub.publish(ego((4401 + i) * MS))
        node.process.send_signal(signal.SIGCONT)
        probe.until(lambda: f'stamp_ns={(4400 + burst) * MS}\n' in node.text(), 20)
        missing = burst - (node.count('Accepted ego state') - accepted)
        reported = sum(int(line.split('Lost ')[1].split()[0])
                       for line in node.text().splitlines() if 'Lost ' in line)
        assert reported == missing > 0


@pytest.mark.parametrize('number', [signal.SIGINT, signal.SIGTERM])
def test_stop_reports_open_windows(tmp_path, number):
    """Stop cleanly without finish and say how many windows were discarded."""
    with window_node(tmp_path) as probe:
        probe.accept(ego(0), short_brake(1), short_brake(2, SECOND))
        assert probe.window_node.stop(number) == 0
        assert probe.window_node.count('discarded 2 open windows') == 1
        probe.settle()
        assert not probe.windows


def speed(ms):
    """Repeat a 0.6 s brake at 3 m/s2 and a slow recovery every six seconds."""
    phase = ms % 6000 / 1000
    return 15.0 - 3 * min(max(phase - 2, 0), 0.6) + 1.8 * min(max(phase - 4, 0), 1.0)


def test_detector_restart_through_real_nodes(tmp_path):
    """Kill the real detector while a window is open, and restart it in the same drive."""
    with window_node(tmp_path, inputs=False) as probe:
        node = probe.window_node
        children = [Child('sts_ego_state_cpp', 'ego_state_node', probe.domain,
                          tmp_path / 'ego.log')]

        def start_detector():
            detector = Child(
                'sts_event_detector_cpp', 'event_detector_node', probe.domain,
                tmp_path / f'detector_{len(children)}.log',
                ['--params-file', config_file('sts_event_detector_cpp'),
                 '--log-level', 'event_detector:=debug'])
            children.append(detector)
            return detector

        odometry = probe.node.create_publisher(Odometry, '/vehicle/odometry', qos(10))
        clock = -50

        def step(detector=None):
            """Send one sample and wait until every running node has processed it."""
            nonlocal clock
            clock += 50
            message = Odometry(child_frame_id='base_link')
            message.header.frame_id = 'odom'
            set_stamp(message.header.stamp, clock * MS)
            message.twist.twist.linear.x = speed(clock)
            odometry.publish(message)
            text = f'Accepted ego state stamp_ns={clock * MS}\n'
            probe.until(lambda: text in node.text()
                        and (detector is None or text in detector.text()), 10)

        def link(detector):
            """Repeat an old sample until the detector has heard the ego node."""
            nonlocal clock
            deadline = time.monotonic() + 15
            while 'ego state' not in detector.text() or 'ego state' not in node.text():
                assert time.monotonic() < deadline, detector.text()[-4000:]
                clock += 50
                message = Odometry(child_frame_id='base_link')
                message.header.frame_id = 'odom'
                set_stamp(message.header.stamp, clock * MS)
                message.twist.twist.linear.x = speed(clock)
                odometry.publish(message)
                probe.settle(0.1)
            probe.settle(1.0)  # The event link has no harmless message to prove it.

        try:
            first = start_detector()
            link(first)
            # Several brakes give the old detector higher IDs than the new one starts with.
            while node.count('Accepted braking event') < 4:
                assert clock < 60000
                step(first)
            open_event = max(int(line.rsplit('=', 1)[1]) for line in node.text().splitlines()
                             if 'Accepted braking event' in line)
            before = node.count('Window ')
            first.process.kill()
            first.process.wait(timeout=5)
            second = start_detector()
            link(second)
            while node.count('Accepted braking event') < 6:
                assert clock < 120000
                step(second)
            restarted = clock
            while clock < restarted + 3000:
                step(second)
            assert node.count('Window ') > before
            assert node.count('Braking detector restarted') == 1
            assert node.count('Rejected') == 0 and node.count('Lost') == 0
            probe.wait_windows(6)
            confirmed = [stamp_ns(w.event.header.stamp) for w in probe.windows]
            assert confirmed == sorted(set(confirmed)) and confirmed[3] == open_event
            identities = [w.event.event_id for w in probe.windows]
            assert identities[4] < identities[3] and identities[5] == identities[4] + 1
            # The first window may lack its start. All others must be complete.
            assert all(w.complete for w in probe.windows[1:])
            assert all(w.closure == ScenarioWindow.CLOSURE_READY for w in probe.windows)
        finally:
            for child in children:
                child.stop()


@pytest.mark.parametrize('override', [
    None, 'pre_context_s:=-0.1', 'post_context_s:=.nan', 'retention_s:=0.0',
    'retention_s:=1.9', 'max_input_gap_s:=0.0', 'max_input_gap_s:=.inf',
    'retention_s:=10000000000.0', 'pre_context_s:=2', 'max_history_samples:=0',
    'max_history_samples:=-1', 'max_window_samples:=0', 'max_window_samples:=10.0',
    'max_pending_windows:=0', 'max_pending_windows:=17', *(f'missing {n}' for n in DEVELOPMENT),
])
def test_invalid_config(tmp_path, override):
    """Refuse to start with a missing, wrongly typed or unusable bound."""
    source = config_file('sts_window_manager_cpp')
    arguments = []
    if override and override.startswith('missing '):
        partial = tmp_path / 'partial.yaml'
        partial.write_text(''.join(line for line in source.read_text().splitlines(True)
                                   if override.split()[1] + ':' not in line))
        arguments = ['--params-file', partial]
    elif override:
        arguments = ['--params-file', source, '-p', override]
    node = Child('sts_window_manager_cpp', 'window_manager_node',
                 random.SystemRandom().randrange(1, 100), tmp_path / 'window.log', arguments)
    try:
        assert node.process.wait(timeout=15) == 1
        assert 'Window manager failed' in node.text()
    finally:
        node.stop()
