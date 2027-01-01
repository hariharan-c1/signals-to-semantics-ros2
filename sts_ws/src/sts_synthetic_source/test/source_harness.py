# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Run the installed source and check both of its streams."""

from contextlib import contextmanager
import json
import math
from pathlib import Path
import re
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from scene_reference import COUNT, PERIOD_NS, reference
from sts_interfaces.msg import ActorStateArray
from test_window_manager_node_integration import Child, qos, stamp_ns
import yaml

PACKAGE = 'sts_synthetic_source'


@contextmanager
def listener(domain):
    """Provide a Python node on its own domain."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=domain,
               signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('listener', context=context, enable_rosout=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def scene_file(scene):
    """Find an installed scene file."""
    return Path(get_package_share_directory(PACKAGE)) / 'config' / f'{scene}.yaml'


def scene_settings(scene):
    """Read the settings of an installed scene."""
    content = yaml.safe_load(scene_file(scene).read_text())
    return content['synthetic_source']['ros__parameters']


def wait_for(*receivers):
    """Write the start list the way a launch file passes it."""
    return {'wait_for_subscribers': json.dumps(receivers)}


def start_source(domain, log, scene, overrides=None):
    """Start the installed command with an installed scene file."""
    arguments = ['--params-file', scene_file(scene)]
    for name, value in (overrides or {}).items():
        arguments += ['-p', f'{name}:={value}']
    return Child(PACKAGE, 'synthetic_source_node', domain, log, arguments)


class Streams:
    """Record both source topics together with the time at which DDS sent them."""

    def __init__(self, node, odometry=True):
        """Subscribe before the source starts, which any odometry subscriber triggers."""
        self.odometry, self.actors, self.sent_ns = [], [], []
        # DDS numbers the messages of a sender from one. The numbers show which samples a
        # busy computer lost on the way, as opposed to samples that were never sent.
        self.odometry_index, self.actor_index = [], []

        def on_odometry(message, info):
            self.sent_ns.append(info['source_timestamp'])
            self.odometry_index.append(info['publication_sequence_number'] - 1)
            self.odometry.append(message)

        def on_actors(message, info):
            self.actor_index.append(info['publication_sequence_number'] - 1)
            self.actors.append(message)

        self._node = node
        self._subscriptions = [node.create_subscription(
            ActorStateArray, '/sts/actors/tracked', on_actors, qos(50))]
        if odometry:
            self._subscriptions.append(node.create_subscription(
                Odometry, '/vehicle/odometry', on_odometry, qos(50)))

    def complete(self, count=COUNT):
        """Report whether every sample of both streams arrived."""
        return self.odometry_index == self.actor_index == list(range(count))

    def sent_monotonic(self):
        """Map each stamp to its sending time on the monotonic clock."""
        offset = time.monotonic_ns() - time.time_ns()
        return {stamp_ns(m.header.stamp): sent + offset
                for m, sent in zip(self.odometry, self.sent_ns, strict=True)}

    def close(self):
        """Stop recording and keep the records."""
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)


def wait_for_exit(executor, source, timeout, each=lambda: None):
    """Keep receiving until the source has ended by itself."""
    deadline = time.monotonic() + timeout
    while source.process.poll() is None:
        assert time.monotonic() < deadline, source.text()
        executor.spin_once(timeout_sec=.005)
        each()
    quiet = time.monotonic() + .3
    while time.monotonic() < quiet:
        executor.spin_once(timeout_sec=.01)


def start_ns(source):
    """Read the start time that the source announced."""
    return int(re.search(r'start_ns=(\d+)', source.text()).group(1))


def assert_streams(streams, scene, start, count=COUNT, odometry=True):
    """Compare every field of each received message with the independent definition."""
    for messages, indices in ((streams.odometry, streams.odometry_index),
                              (streams.actors, streams.actor_index))[not odometry:]:
        assert messages and indices == sorted(set(indices)) and indices[-1] < count
        assert [stamp_ns(m.header.stamp) for m in messages] == [
            start + i * PERIOD_NS for i in indices]

    def close(actual, expected):
        return math.isclose(actual, expected, rel_tol=0, abs_tol=1e-9)

    for index, odometry in zip(streams.odometry_index, streams.odometry):
        x, speed, *_ = reference(scene, index)
        assert (odometry.header.frame_id, odometry.child_frame_id) == ('odom', 'base_link')
        pose, twist = odometry.pose.pose, odometry.twist.twist
        assert close(pose.position.x, x) and close(twist.linear.x, speed)
        assert (pose.position.y, pose.position.z, twist.linear.y, twist.linear.z) == (0,) * 4
        rotation = pose.orientation
        assert (rotation.x, rotation.y, rotation.z, rotation.w) == (0, 0, 0, 1)
        assert (twist.angular.x, twist.angular.y, twist.angular.z) == (0, 0, 0)
        assert not odometry.pose.covariance.any() and not odometry.twist.covariance.any()

    for index, actors in zip(streams.actor_index, streams.actors):
        _, _, relative_x, y, vy = reference(scene, index)
        assert actors.header.frame_id == 'base_link'
        actor, = actors.actors
        assert (actor.track_id, actor.classification) == (1, actor.CLASS_VEHICLE)
        assert close(actor.position.x, relative_x) and close(actor.position.y, y)
        assert actor.position.z == .75
        assert close(actor.velocity.x, 12.) and close(actor.velocity.y, vy)
        assert actor.velocity.z == 0
        assert close(actor.yaw_rad, math.atan(vy / 12))
        assert (actor.size.x, actor.size.y, actor.size.z) == (4.5, 1.8, 1.5)
        assert actor.yaw_valid and actor.velocity_valid and actor.size_valid
