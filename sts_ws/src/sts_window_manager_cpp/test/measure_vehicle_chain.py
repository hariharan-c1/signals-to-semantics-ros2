# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Collect M2.4C installed-chain drives in an external measurement directory."""

import argparse
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import subprocess
import time

from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sts_interfaces.msg import BrakeEvent
from test_window_manager_node_integration import (
    Child, config_file, MS, qos, set_stamp, window_node)


MOTION = [(1000, 1600, -3.), (2000, 3000, 1.8), (3500, 3800, -2.5),
          (4500, 5250, 1.), (6000, 6800, -2.8), (7500, 8300, 2.8)]


def speed(ms):
    """Repeat the frozen three-brake motion with the agreed context padding."""
    phase = ms % 13000 - 1000
    return 15. + sum(a * max(0, min(phase, end) - start) / 1000 for start, end, a in MOTION)


@contextmanager
def chain(directory):
    """Discover each installed link before sending input on an isolated domain."""
    with window_node(directory, inputs=False) as probe, ExitStack() as stack:
        probe.children = [probe.window_node]
        nodes = [('sts_event_detector_cpp', 'event_detector_node', 'event_detector'),
                 ('sts_ego_state_cpp', 'ego_state_node', 'ego_state')]
        for package, name, logger in nodes:
            args = ['--log-level', f'{logger}:=debug']
            if logger == 'event_detector':
                args += ['--params-file', config_file(package)]
            child = Child(package, name, probe.domain, directory / f'{logger}.log', args)
            stack.callback(child.stop)
            probe.children.append(child)
        probe.events = []
        probe.event_times = []

        def observe(event):
            probe.event_times.append(time.monotonic_ns())
            probe.events.append(event)

        observer = probe.node.create_subscription(
            BrakeEvent, '/sts/events/braking', observe, qos(10))
        probe.odom = probe.node.create_publisher(Odometry, '/vehicle/odometry', qos(10))
        subscriptions = probe.node.get_subscriptions_info_by_topic
        probe.until(lambda: probe.odom.get_subscription_count() == 1
                    and observer.get_publisher_count() == 1
                    and len(subscriptions('/sts/ego/state')) == 2
                    and len(probe.node.get_publishers_info_by_topic('/sts/ego/state')) == 1
                    and len(subscriptions('/sts/events/braking')) == 2,
                    15)
        probe.settle(1.)
        yield probe
        assert all(child.process.poll() is None for child in probe.children)


def rss(children):
    """Read child resident sizes in KiB in window, detector, ego order."""
    pids = [child.process.pid for child in children]
    result = subprocess.check_output(['ps', '-o', 'pid=,rss=', '-p', ','.join(map(str, pids))],
                                     text=True)
    by_pid = dict(tuple(map(int, row.split())) for row in result.splitlines())
    return [by_pid[pid] for pid in pids]


def send(probe, stamp):
    """Publish a signed source observation with a monotonic wall-time marker."""
    message = Odometry(child_frame_id='base_link')
    message.header.frame_id = 'odom'
    set_stamp(message.header.stamp, stamp)
    message.twist.twist.linear.x = speed(stamp // MS)
    sent = time.monotonic_ns()
    probe.odom.publish(message)
    return sent


def drive(probe, stamps, burst=1):
    """Schedule absolute deadlines while consuming events and windows."""
    sent = {}
    start = time.monotonic_ns() + 100 * MS
    for i in range(0, len(stamps), burst):
        deadline = start + stamps[i]
        while (remaining := deadline - time.monotonic_ns()) > 0:
            probe.executor.spin_once(timeout_sec=min(.01, remaining / 1e9))
        for stamp in stamps[i:i + burst]:
            sent[stamp] = send(probe, stamp)
    return sent


def drain(probe, stamp):
    """Wait for the sentinel, then observe a whole second of event quiet."""
    key = f'ego state stamp_ns={stamp}\n'
    probe.until(lambda: all(key in node.text() for node in probe.children), 15)
    count = len(probe.events)
    quiet = time.monotonic()
    deadline = quiet + 15
    while time.monotonic() - quiet < 1:
        assert time.monotonic() < deadline
        probe.executor.spin_once(timeout_sec=.01)
        if len(probe.events) != count:
            count = len(probe.events)
            quiet = time.monotonic()


def save(directory, probe, sent, finish=False):
    """Store bounded timing data and synthetic wire observations outside the checkout."""
    drain(probe, max(sent))
    if finish:
        last_id = probe.events[-1].event_id if probe.events else 0
        deadline = time.monotonic() + 10
        while True:
            result = probe.finish(max(sent), last_id)
            if result.finished:
                break
            assert time.monotonic() < deadline
            probe.settle(.05)
        probe.wait_windows(result.last_window_id)
    probe.settle(.25)
    for name, messages in [('event', probe.events), ('window', probe.windows)]:
        for i, message in enumerate(messages):
            (directory / f'{name}-{i}.cdr').write_bytes(
                serialize_message(message))
    return {'sent': list(sent.items()), 'events': probe.event_times,
            'windows': probe.received_ns, 'finish': finish}


def measure(directory, hz, duration, burst):
    """Measure one drive once, retaining the observations even on a missed gate."""
    directory.mkdir()
    os.environ['ROS_LOG_DIR'] = str(directory)
    with chain(directory) as probe:
        start = rss(probe.children)
        stamps = list(range(0, (duration * 1000 + 1) * MS, (1000 // hz) * MS))
        sent = drive(probe, stamps, burst)
        end = rss(probe.children)
        result = save(directory, probe, sent, finish=duration == 600)
        result.update(hz=hz, duration=duration, burst=burst, rss_before=start, rss_after=end)
        (directory / 'run.json').write_text(json.dumps(result))
        print(directory, len(sent), len(probe.events), len(probe.windows), start, end, flush=True)


def main():
    """Run the predeclared local measurement sequence."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('suite', choices=['endurance', 'reference', 'stress', 'smoke'])
    args = parser.parse_args()
    args.directory.mkdir(exist_ok=True)
    trials = {'reference': [(20, 13, 1)] * 7, 'endurance': [(20, 600, 1)],
              'stress': [(50, 13, 1), (100, 13, 1), (500, 13, 25)], 'smoke': [(20, 10, 1)]}
    for i, (hz, seconds, burst) in enumerate(trials[args.suite]):
        measure(args.directory / f'{args.suite}-{i+1}', hz, seconds, burst)


if __name__ == '__main__':
    main()
