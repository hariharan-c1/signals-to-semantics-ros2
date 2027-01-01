# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the installed source node and the actor contract across languages."""

import os
import random
import signal
import subprocess
import time

from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from source_harness import (
    assert_streams, listener, start_ns, start_source, Streams, wait_for, wait_for_exit)
from sts_interfaces.msg import ActorState, ActorStateArray
from test_window_manager_node_integration import environment, qos

SHORT = {'duration_s': 1.0}


@pytest.fixture(autouse=True)
def ros_logs(tmp_path, monkeypatch):
    """Keep the logs inside the test directory."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))


def spin(executor, condition, timeout=15):
    """Wait for a condition with a deadline."""
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline
        executor.spin_once(timeout_sec=.01)


@pytest.fixture
def domain():
    """Isolate each test."""
    return random.SystemRandom().randrange(1, 100)


def test_waits_then_plays_once(tmp_path, domain):
    """Send nothing without a consumer, then exactly the scene, then exit cleanly."""
    source = start_source(domain, tmp_path / 'source.log', 'cut_in', SHORT)
    try:
        with listener(domain) as (node, executor):
            def publishers():
                return node.get_publishers_info_by_topic('/vehicle/odometry')

            spin(executor, publishers)
            time.sleep(1.5)
            assert source.text().count('Waiting for a subscriber') == 1
            assert 'Started scene' not in source.text()
            for topic in ('/vehicle/odometry', '/sts/actors/tracked'):
                endpoint, = node.get_publishers_info_by_topic(topic)
                assert endpoint.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                assert endpoint.qos_profile.durability == DurabilityPolicy.VOLATILE
            streams = Streams(node)
            wait_for_exit(executor, source, 15)
            assert source.process.returncode == 0, source.text()
            assert_streams(streams, 'cut_in', start_ns(source), 21)
            assert 'Finished scene samples=21' in source.text()
            assert 'WARN' not in source.text()
    finally:
        source.stop()


def test_pause_delays_but_never_skips(tmp_path, domain):
    """Freeze the source for a while and require unchanged content."""
    source = start_source(domain, tmp_path / 'source.log', 'cut_in', {'duration_s': 2.0})
    try:
        with listener(domain) as (node, executor):
            streams = Streams(node)
            spin(executor, lambda: len(streams.odometry) >= 10)
            source.process.send_signal(signal.SIGSTOP)
            time.sleep(.6)
            source.process.send_signal(signal.SIGCONT)
            wait_for_exit(executor, source, 15)
            assert source.process.returncode == 0
            assert_streams(streams, 'cut_in', start_ns(source), 41)
            assert max(b - a for a, b in zip(streams.sent_ns, streams.sent_ns[1:])) > 5e8
    finally:
        source.stop()


@pytest.mark.parametrize('overrides, reason', [
    ({'ego_speed_mps': 3.0}, 'ego_brake_decel_mps2 would make the ego vehicle drive backwards'),
    ({'duration_s': 0.0}, 'duration_s must be a positive multiple'),
    ({'actor_speed_mps': '.nan'}, 'actor_speed_mps must be finite'),
    ({'ego_speed_mps': 15}, 'ego_speed_mps'),
    ({'ego_speed_mps': 'fast'}, 'ego_speed_mps'),
    ({'wait_timeout_s': 0.0}, 'wait_timeout_s must be finite and positive'),
    (wait_for('/vehicle/odometry'), 'wait_for_subscribers needs')])
def test_impossible_setting_stops_the_node(tmp_path, domain, overrides, reason):
    """Exit with an error that names the setting."""
    source = start_source(domain, tmp_path / 'source.log', 'cut_in', overrides)
    try:
        assert source.process.wait(timeout=15) == 1
        assert 'Synthetic source failed' in source.text() and reason in source.text()
        assert 'Traceback' not in source.text()
    finally:
        source.stop()


def test_missing_setting_stops_the_node(tmp_path, domain, monkeypatch):
    """Require every setting instead of guessing a default."""
    config = tmp_path / 'config'
    config.mkdir()
    share = tmp_path
    monkeypatch.setattr('source_harness.get_package_share_directory', lambda _: share)
    (config / 'partial.yaml').write_text(
        'synthetic_source:\n  ros__parameters:\n    duration_s: 1.0\n')
    source = start_source(domain, tmp_path / 'source.log', 'partial')
    try:
        assert source.process.wait(timeout=15) == 1
        assert 'Synthetic source failed' in source.text() and 'ego_speed_mps' in source.text()
        assert 'Traceback' not in source.text()
    finally:
        source.stop()


def test_interrupt_is_not_success(tmp_path, domain):
    """Report an unfinished scene through the exit code."""
    source = start_source(domain, tmp_path / 'source.log', 'cut_in')
    try:
        with listener(domain) as (node, executor):
            streams = Streams(node)
            spin(executor, lambda: len(streams.odometry) >= 5)
            assert source.stop(signal.SIGINT) == 1
            assert 'Finished scene' not in source.text()
            assert 'Traceback' not in source.text()
    finally:
        source.stop()


def reader(domain, name):
    """Add one named listener for both topics."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain,
               signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(name, context=context, enable_rosout=False)
    return node, Streams(node)


def leave(node):
    """Remove a listener properly, so that the others hear of it at once."""
    context = node.context
    node.destroy_node()
    rclpy.shutdown(context=context)


def wait_for_text(source, text, count=1, timeout=15):
    """Wait for a line in the log of the source."""
    deadline = time.monotonic() + timeout
    while source.text().count(text) < count:
        assert time.monotonic() < deadline and source.process.poll() is None, source.text()
        time.sleep(.01)


def test_start_list_waits_for_everyone(tmp_path, domain):
    """Name what is missing, start over when a receiver leaves, and lose no first sample."""
    wanted = wait_for('/vehicle/odometry recorder', '/sts/actors/tracked recorder',
                      '/vehicle/odometry late_node')
    recorder, _ = reader(domain, 'recorder')
    source = start_source(domain, tmp_path / 'source.log', 'cut_in', {**SHORT, **wanted})
    missing = 'Waiting for /vehicle/odometry late_node (not there)\n'
    nodes = [recorder]
    try:
        wait_for_text(source, missing)
        time.sleep(1.5)
        assert 'Started scene' not in source.text()
        # All are there, but one leaves before the second of settling is over.
        visitor, _ = reader(domain, 'late_node')
        nodes.append(visitor)
        spin_until = time.monotonic() + 10
        while len(recorder.get_subscriptions_info_by_topic('/vehicle/odometry')) < 2:
            assert time.monotonic() < spin_until
            time.sleep(.005)
        time.sleep(.3)
        leave(nodes.pop())
        wait_for_text(source, missing, count=2)
        time.sleep(1.5)
        assert 'Started scene' not in source.text()
        returned_ns = time.time_ns()
        late, streams = reader(domain, 'late_node')
        nodes.append(late)
        executor = SingleThreadedExecutor(context=late.context)
        executor.add_node(late)
        wait_for_exit(executor, source, 20)
        executor.shutdown()
        assert source.process.returncode == 0, source.text()
        # The full second of settling counts again from the return.
        assert start_ns(source) - returned_ns >= 1_000_000_000
        assert streams.complete(21)
        assert_streams(streams, 'cut_in', start_ns(source), 21)
    finally:
        source.stop()
        for node in nodes:
            leave(node)


def test_misspelled_receiver_stops_after_the_limit(tmp_path, domain):
    """End with an error that names the receiver instead of waiting forever."""
    recorder, _ = reader(domain, 'recorder')
    wanted = wait_for('/vehicle/odometry recorder', '/vehicle/odometry ego_sate')
    source = start_source(domain, tmp_path / 'source.log', 'cut_in',
                          {**SHORT, **wanted, 'wait_timeout_s': 2.0})
    try:
        begin = time.monotonic()
        assert source.process.wait(timeout=20) == 1
        assert time.monotonic() - begin > 2
        assert ('not ready after 2.0 s: /vehicle/odometry ego_sate (not there)\n'
                in source.text())
        assert 'Started scene' not in source.text() and 'Traceback' not in source.text()
    finally:
        source.stop()
        leave(recorder)


@pytest.mark.parametrize('kind, durability, problem', [
    (Odometry, DurabilityPolicy.TRANSIENT_LOCAL, 'incompatible QoS'),
    (ActorStateArray, DurabilityPolicy.VOLATILE, 'other message type or version')])
def test_receiver_without_a_connection_stops_the_source(
        tmp_path, domain, kind, durability, problem):
    """Refuse a receiver with the right name and topic that ROS never connects."""
    with listener(domain) as (node, _):
        received = []
        node.create_subscription(kind, '/vehicle/odometry', received.append, qos(10, durability))
        source = start_source(domain, tmp_path / 'source.log', 'cut_in', {
            **SHORT, **wait_for('/vehicle/odometry listener'), 'wait_timeout_s': 2.0})
        try:
            assert source.process.wait(timeout=20) == 1
            assert (f'not ready after 2.0 s: /vehicle/odometry listener ({problem})\n'
                    in source.text())
            assert 'Started scene' not in source.text() and not received
        finally:
            source.stop()


def full_actor(number):
    """Build an actor in which every field has its own value."""
    actor = ActorState(track_id=number, classification=ActorState.CLASS_CYCLIST, yaw_rad=-.7,
                       yaw_valid=True, velocity_valid=True, size_valid=True)
    for index, vector in enumerate((actor.position, actor.velocity, actor.size)):
        vector.x, vector.y, vector.z = (index + 1.1, -index - 2.2, index + 1 / 3)
    return actor


def as_lines(message):
    """Write a list the way the C++ reader does."""
    stamp = message.header.stamp
    yield ['L', stamp.sec, stamp.nanosec, message.header.frame_id, len(message.actors)]
    for a in message.actors:
        yield ['A', a.track_id, a.classification, a.position.x, a.position.y, a.position.z,
               a.yaw_rad, a.velocity.x, a.velocity.y, a.velocity.z, a.size.x, a.size.y,
               a.size.z, a.yaw_valid, a.velocity_valid, a.size_valid]


def test_cpp_reads_python_lists(tmp_path, domain):
    """Exchange full, empty and partly invalid lists with a C++ program."""
    messages = [
        ActorStateArray(actors=[full_actor(1), full_actor(4_294_967_295)]), ActorStateArray(),
        ActorStateArray(actors=[ActorState(track_id=2)])]
    for index, message in enumerate(messages):
        message.header.frame_id = 'base_link'
        message.header.stamp.sec, message.header.stamp.nanosec = 7, 50_000_000 * index
    log = tmp_path / 'reader.log'
    with log.open('w') as stream:
        reader = subprocess.Popen([os.environ['ACTOR_READER']], stdout=stream,
                                  env=environment(domain, tmp_path))
    try:
        with listener(domain) as (node, executor):
            publisher = node.create_publisher(ActorStateArray, '/sts/actors/tracked', qos(10))
            spin(executor, lambda: publisher.get_subscription_count() == 1)
            time.sleep(1.)
            for message in messages:
                publisher.publish(message)
            expected = [line for message in messages for line in as_lines(message)]
            spin(executor, lambda: len(log.read_text().splitlines()) == len(expected))
        for text, values in zip(log.read_text().splitlines(), expected, strict=True):
            tokens = text.split()
            assert len(tokens) == len(values)
            for token, value in zip(tokens, values):
                assert (token == value if isinstance(value, str) else float(token) == value)
    finally:
        reader.terminate()
        reader.wait(timeout=5)
