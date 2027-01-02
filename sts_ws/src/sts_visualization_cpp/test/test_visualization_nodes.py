# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the transform and the markers of all scenes from the installed nodes."""

from contextlib import contextmanager
import math
import random
import time

from nav_msgs.msg import Odometry
import pytest
from rclpy.time import Time
from scene_reference import COUNT, PERIOD_NS, reference, SCENES
from source_harness import listener
from sts_interfaces.msg import ActorState, ActorStateArray, BrakeEvent
from test_window_manager_node_integration import Child, config_file, qos, set_stamp, stamp_ns
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
from visualization_msgs.msg import Marker, MarkerArray

START = 1_798_735_975_742_544_123
PACKAGE = 'sts_visualization_cpp'


def close(actual, expected):
    """Compare within the approved tolerance."""
    return math.isclose(actual, expected, rel_tol=0, abs_tol=1e-9)


def odometry(stamp, x, yaw=0.):
    """Describe our own car."""
    message = Odometry(child_frame_id='base_link')
    message.header.frame_id = 'odom'
    set_stamp(message.header.stamp, stamp)
    message.pose.pose.position.x = x
    message.pose.pose.orientation.z = math.sin(yaw / 2)
    message.pose.pose.orientation.w = math.cos(yaw / 2)
    return message


def actors(stamp, x, y):
    """Describe one other car."""
    actor = ActorState(track_id=1, yaw_valid=True, size_valid=True)
    actor.position.x, actor.position.y, actor.position.z = x, y, .75
    actor.size.x, actor.size.y, actor.size.z = 4.5, 1.8, 1.5
    message = ActorStateArray(actors=[actor])
    message.header.frame_id = 'base_link'
    set_stamp(message.header.stamp, stamp)
    return message


class Graph:
    """Drive both nodes and keep everything that they send."""

    def __init__(self, node, executor, children, prefix):
        """Create all ends and wait until both directions are connected."""
        self.executor, self.children = executor, children
        self.transforms, self.markers = [], []
        node.create_subscription(
            TFMessage, '/tf', lambda m: self.transforms.extend(m.transforms), qos(1000))
        node.create_subscription(
            MarkerArray, '/sts/visualization/markers', self.markers.append, qos(1000))
        self.odometry = node.create_publisher(Odometry, '/vehicle/odometry', qos(100))
        self.actors = node.create_publisher(ActorStateArray, '/sts/actors/tracked', qos(100))
        self.events = node.create_publisher(BrakeEvent, '/sts/events/braking', qos(10))
        self.until(lambda: self.odometry.get_subscription_count() == 2
                   and self.actors.get_subscription_count() == 1
                   and self.events.get_subscription_count() == 1)
        # Repeat a harmless early sample until both nodes have answered.
        deadline = time.monotonic() + 20
        stamp = START - 60 * 10**9
        while not (self.transforms and self.markers):
            assert time.monotonic() < deadline, self.logs()
            self.odometry.publish(odometry(stamp, 0.))
            stamp += 10**6
            self.settle(.05)
        self.settle(.3)
        self.transforms.clear()
        self.markers.clear()

    def logs(self):
        """Read both node logs."""
        return ''.join(child.text() for child in self.children)

    def until(self, condition, timeout=20):
        """Receive until something has happened."""
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, self.logs()
            self.executor.spin_once(timeout_sec=.005)

    def settle(self, seconds):
        """Receive for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.005)

    def drawn(self, ns, marker_id=0):
        """List all drawn markers of one kind."""
        return [m for array in self.markers for m in array.markers
                if (m.ns, m.id, m.action) == (ns, marker_id, Marker.ADD)]


@contextmanager
def graph(directory, prefix=''):
    """Start both installed nodes."""
    domain = random.SystemRandom().randrange(1, 100)
    name = ['-p', f'frame_prefix:={prefix}'] if prefix else []
    children = [
        Child(PACKAGE, 'odometry_tf_node', domain, directory / 'tf.log', name),
        Child(PACKAGE, 'scene_markers_node', domain, directory / 'markers.log',
              ['--params-file', config_file(PACKAGE), *name])]
    try:
        with listener(domain) as (node, executor):
            yield Graph(node, executor, children, prefix)
        assert all(child.process.poll() is None for child in children)
    finally:
        for child in children:
            child.stop()


@pytest.fixture(autouse=True)
def ros_logs(tmp_path, monkeypatch):
    """Keep the logs inside the test directory."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))


@pytest.mark.parametrize('scene', SCENES)
def test_every_sample_of_a_scene(tmp_path, scene):
    """Match the reference with the transform and with both cars on the road."""
    with graph(tmp_path) as run:
        stamps = [START + index * PERIOD_NS for index in range(COUNT)]
        for index, stamp in enumerate(stamps):
            x, _, ahead, side, _ = reference(scene, index)
            # Let the actor list overtake its transform half of the time.
            pair = [(run.odometry, odometry(stamp, x)), (run.actors, actors(stamp, ahead, side))]
            for publisher, message in pair if index % 2 else reversed(pair):
                publisher.publish(message)
            run.settle(.004)
        run.until(lambda: len(run.drawn('actors', 1)) >= COUNT and len(run.transforms) >= COUNT)
        run.settle(.2)

        assert [stamp_ns(t.header.stamp) for t in run.transforms] == stamps
        assert {(t.header.frame_id, t.child_frame_id) for t in run.transforms} == {
            ('odom', 'base_link')}
        memory = Buffer()
        for index, transform in enumerate(run.transforms):
            x = reference(scene, index)[0]
            assert close(transform.transform.translation.x, x)
            memory.set_transform(transform, 'test')
            found = memory.lookup_transform('odom', 'base_link', Time(nanoseconds=stamps[index]))
            assert close(found.transform.translation.x, x)

        ego, other = run.drawn('ego'), run.drawn('actors', 1)
        assert [stamp_ns(m.header.stamp) for m in ego] == stamps
        assert [stamp_ns(m.header.stamp) for m in other] == stamps
        for index, (own, car) in enumerate(zip(ego, other)):
            x, _, ahead, side, _ = reference(scene, index)
            assert own.header.frame_id == car.header.frame_id == 'odom'
            assert close(own.pose.position.x, x + 1.5) and own.pose.position.y == 0
            assert close(car.pose.position.x, 31 + .6 * index)
            assert close(car.pose.position.x, x + ahead) and close(car.pose.position.y, side)
        final = other[-1].pose.position.y
        assert close(final, 0. if scene == 'cut_in' else 3.5)
        assert not run.drawn('brakes', 1)
        assert 'WARN' not in run.logs()


def test_turned_car_and_prefix(tmp_path):
    """Use the rotation and put the prefix before every frame."""
    with graph(tmp_path, 'left/') as run:
        run.odometry.publish(odometry(START, 100., math.pi / 2))
        run.actors.publish(actors(START, 30., 3.5))
        run.until(lambda: run.drawn('actors', 1))
        car = run.drawn('actors', 1)[0]
        assert close(car.pose.position.x, 96.5) and close(car.pose.position.y, 30.)
        assert car.header.frame_id == 'left/odom'
        transform, = run.transforms
        assert (transform.header.frame_id, transform.child_frame_id) == (
            'left/odom', 'left/base_link')


def test_late_actors_use_the_transform_of_their_own_moment(tmp_path):
    """Place a late list where our car was then, although newer transforms are known."""
    with graph(tmp_path) as run:
        for index in range(6):
            run.odometry.publish(odometry(START + index * PERIOD_NS, .75 * index))
        run.until(lambda: len(run.transforms) == 6 and len(run.drawn('ego')) == 6)
        run.settle(.1)
        for index in (1, 2):
            run.actors.publish(actors(START + index * PERIOD_NS, 20., 0.))
        run.until(lambda: len(run.drawn('actors', 1)) == 2)
        places = [marker.pose.position.x for marker in run.drawn('actors', 1)]
        assert close(places[0], 20.75) and close(places[1], 21.5)


def test_missing_transform_is_reported_and_not_guessed(tmp_path):
    """Draw nothing for a moment without a transform, and continue afterwards."""
    with graph(tmp_path) as run:
        run.odometry.publish(odometry(START, 0.))
        run.until(lambda: run.drawn('ego'))
        for index in (1, 2, 3):
            run.actors.publish(actors(START + index * PERIOD_NS, 20., 0.))
        run.until(lambda: 'Dropped 3 actor lists without a transform' in run.logs(), 10)
        assert not run.drawn('actors', 1)
        later = START + 4 * PERIOD_NS
        run.odometry.publish(odometry(later, 3.))
        run.actors.publish(actors(later, 20., 0.))
        run.until(lambda: run.drawn('actors', 1))
        assert close(run.drawn('actors', 1)[-1].pose.position.x, 23.)


def test_wrong_frames_are_rejected(tmp_path):
    """Refuse odometry and actor lists that belong to other frames."""
    with graph(tmp_path) as run:
        wrong = odometry(START, 5.)
        wrong.header.frame_id = 'map'
        run.odometry.publish(wrong)
        other = actors(START, 20., 0.)
        other.header.frame_id = 'odom'
        run.actors.publish(other)
        run.until(lambda: run.logs().count('Rejected odometry: frame_id must be odom') == 2
                  and 'Rejected message: frame must be base_link' in run.logs())
        run.settle(.2)
        assert not run.transforms and not run.markers


def test_missing_setting_stops_the_node(tmp_path):
    """Refuse to draw with an unknown car size."""
    child = Child(PACKAGE, 'scene_markers_node', 99, tmp_path / 'log')
    try:
        assert child.process.wait(timeout=15) == 1
        assert 'Scene markers failed' in child.text() and 'ego_front_m' in child.text()
    finally:
        child.stop()
