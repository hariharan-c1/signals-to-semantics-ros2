# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check what the view command draws for a live scene and for two recordings."""

from pathlib import Path
import random
import signal
import threading
import time

from ament_index_python.packages import get_package_share_directory
from launch_runner import compare, replay, scene, view
from nav_msgs.msg import Odometry
import pytest
from run_checks import assert_nodes, assert_recording
from scene_reference import COUNT, PERIOD_NS
from source_harness import listener
from sts_bringup.compare_recordings import read
from sts_bringup.graph import TOPICS
from sts_bringup.play_recordings import schedule
from test_window_manager_node_integration import qos, stamp_ns
from visualization_msgs.msg import Marker, MarkerArray
import yaml

MARKERS = '/sts/visualization/markers'
MS = 1_000_000


class Pictures:
    """Collect the markers and the odometry of one or two roads."""

    def __init__(self, node, prefixes):
        """Subscribe before anything is drawn."""
        self.arrays = {prefix: [] for prefix in prefixes}
        self.sent_ns = {prefix: [] for prefix in prefixes}
        for prefix in prefixes:
            node.create_subscription(
                MarkerArray, prefix + MARKERS, self.arrays[prefix].append, qos(1000))

            def on_odometry(_, info, prefix=prefix):
                self.sent_ns[prefix].append(info['source_timestamp'])

            node.create_subscription(
                Odometry, prefix + '/vehicle/odometry', on_odometry, qos(1000))

    def drawn(self, prefix, ns):
        """List all drawn markers of one kind."""
        return [m for array in self.arrays[prefix] for m in array.markers
                if m.ns == ns and m.action == Marker.ADD]


def receive(executor):
    """Keep receiving while a command runs."""
    def during(*_):
        end = time.monotonic() + .1
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.01)
    return during


def assert_picture(pictures, prefix, messages, frame):
    """Compare the drawn road with the recorded messages."""
    odometry, actors = messages[TOPICS[0]], messages[TOPICS[1]]
    start = stamp_ns(odometry[0].header.stamp)
    ego, other = pictures.drawn(prefix, 'ego'), pictures.drawn(prefix, 'actors')
    # Name the missing samples: the first ones point to a view that joined late.
    sent = [stamp_ns(o.header.stamp) for o in odometry]
    missing = {}
    for name, drawn in (('ego', ego), ('actors', other)):
        seen = {stamp_ns(m.header.stamp) for m in drawn}
        missing[name] = [index for index, stamp in enumerate(sent) if stamp not in seen]
    assert missing == {'ego': [], 'actors': []}, f'not drawn: {missing}'
    assert len(ego) == len(other) == COUNT
    for own, car, source, actor in zip(ego, other, odometry, actors):
        assert own.header.frame_id == car.header.frame_id == frame
        assert own.header.stamp == car.header.stamp == source.header.stamp
        x = source.pose.pose.position.x
        assert own.pose.position.x == pytest.approx(x + 1.5, abs=1e-9)
        place = actor.actors[0].position
        assert car.pose.position.x == pytest.approx(x + place.x, abs=1e-9)
        assert car.pose.position.y == pytest.approx(place.y, abs=1e-9)
    # The red line must not show knowledge that the system did not have yet.
    event, = messages['/sts/events/braking']
    confirmed = stamp_ns(event.header.stamp)
    for array in pictures.arrays[prefix]:
        newest = max((stamp_ns(m.header.stamp) for m in array.markers if m.ns == 'ego'),
                     default=confirmed)
        if any(m.ns == 'brakes' for m in array.markers):
            assert newest >= confirmed
    line = pictures.drawn(prefix, 'brakes')[0]
    places = [o.pose.pose.position.x for o in odometry
              if start + 4100 * MS <= stamp_ns(o.header.stamp) <= start + 5700 * MS]
    assert [p.x for p in line.points] == pytest.approx(places, abs=1e-9)
    assert pictures.drawn(prefix, 'brake_labels')[0].text == 'Brake 1: -14 km/h'
    assert pictures.drawn(prefix, 'windows')[0].text == 'Window 1: complete\n113 samples'


def only_the_view_is_missing(text):
    """Report whether the scene waits for nobody but the view."""
    waiting = [line for line in text.splitlines() if 'Waiting for' in line]
    others = ('ego_state', 'event_detector', 'window_manager', 'rosbag2_recorder')
    return bool(waiting) and not any(name in waiting[-1] for name in others)


def watch_live(directory, late=False):
    """Play the cut-in with a live view that starts before the scene or joins late."""
    domain = random.SystemRandom().randrange(1, 100)
    finished, shown = threading.Event(), {}

    def stop_when_finished(process, *_):
        if finished.is_set() and not shown.get('stopped'):
            shown['stopped'] = True
            process.send_signal(signal.SIGINT)

    def watch():
        shown['view'] = view(directory / 'view', during=stop_when_finished, domain=domain)

    with listener(domain) as (node, executor):
        pictures = Pictures(node, [''])
        watcher = threading.Thread(target=watch)

        def during(_, __, text):
            receive(executor)()
            if watcher.ident is None and only_the_view_is_missing(text):
                # Without the view on its list, the scene would start within this time.
                shown.setdefault('alone', time.monotonic())
                if time.monotonic() - shown['alone'] > 2.5:
                    assert 'Started scene' not in text, text
                    watcher.start()

        try:
            if not late:
                watcher.start()
                end = time.monotonic() + 20
                while node.count_publishers(MARKERS) == 0 or node.count_publishers('/tf') == 0:
                    assert time.monotonic() < end
                    time.sleep(.05)
                time.sleep(1.)
            live = scene(directory / 'cut_in', 'cut_in', 'output:=first', 'view:=true',
                         'log_level:=debug', during=during, domain=domain)
            receive(executor)()
        finally:
            finished.set()
            if watcher.ident is not None:
                watcher.join(timeout=40)
    assert 'view' in shown, live.text
    return live, pictures, shown['view']


@pytest.fixture(scope='module')
def recordings(tmp_path_factory):
    """Record the cut-in while a live view runs, and its control without a view."""
    directory = tmp_path_factory.mktemp('recordings')
    live, pictures, shown = watch_live(directory)
    assert live.code == 0, live.text
    control = scene(directory / 'control', 'braking_without_cut_in', 'output:=second')
    assert control.code == 0, control.text
    return (live, directory / 'cut_in' / 'first', directory / 'control' / 'second',
            pictures, shown)


def test_live_view_draws_and_disturbs_nothing(tmp_path, recordings):
    """Show a live scene while every node still gets every sample."""
    live, recording, _, pictures, shown = recordings
    assert_nodes(live, assert_recording(recording, 'cut_in'))
    again = replay(tmp_path / 'replay', recording, 'output:=recording', 'rate:=5.0')
    assert again.code == 0, again.text
    assert compare(str(recording), str(tmp_path / 'replay' / 'recording')).returncode == 0
    assert_picture(pictures, '', read(str(recording)), 'odom')
    assert pictures.drawn('', 'actors')[-1].pose.position.y == pytest.approx(0, abs=1e-9)
    assert '[WARN]' not in shown.text, shown.text


def test_scene_waits_for_a_late_view(tmp_path):
    """Start the view last and still draw the scene from its first sample."""
    live, pictures, shown = watch_live(tmp_path, late=True)
    assert live.code == 0, live.text
    assert '[WARN]' not in shown.text, shown.text
    # The last paths hold all samples that the view got, also if this test missed a picture.
    for name in ('ego_path', 'actor_paths'):
        assert len(pictures.drawn('', name)[-1].points) == COUNT


def test_two_recordings_side_by_side(tmp_path, recordings):
    """Start both together under their own names and show the one difference."""
    _, cut_in, control, _, _ = recordings
    domain = random.SystemRandom().randrange(1, 100)
    with listener(domain) as (node, executor):
        pictures = Pictures(node, ['/left', '/right'])
        run = view(tmp_path / 'view', f'recording:={cut_in}', f'compare:={control}', 'rate:=2.0',
                   during=receive(executor), domain=domain)
        receive(executor)()
    assert run.code == 0, run.text
    assert '[WARN]' not in run.text, run.text
    for side, recording in (('left', cut_in), ('right', control)):
        assert_picture(pictures, f'/{side}', read(str(recording)), f'{side}/odom')
    left, right = pictures.sent_ns['/left'], pictures.sent_ns['/right']
    assert len(left) == len(right) == COUNT
    assert max(abs(a - b) for a, b in zip(left, right)) < 50 * MS
    titles = [pictures.drawn(side, 'title')[0].text for side in ('/left', '/right')]
    assert titles == [cut_in.name, control.name]
    ends = [pictures.drawn(side, 'actors')[-1].pose.position.y for side in ('/left', '/right')]
    assert ends == pytest.approx([0., 3.5], abs=1e-9)
    # Our own car drives the same way in both pictures.
    own = [[m.pose.position.x for m in pictures.drawn(side, 'ego')]
           for side in ('/left', '/right')]
    assert own[0] == pytest.approx(own[1], abs=1e-9)


@pytest.mark.parametrize('arguments, reason', [
    (('compare:=somewhere',), 'compare needs a recording'),
    (('recording:=nowhere',), 'play_recordings')])
def test_wrong_arguments(tmp_path, arguments, reason):
    """End with an error and the cause."""
    run = view(tmp_path / 'view', *arguments)
    assert run.code == 1 and reason in run.text


def test_window_layouts_show_the_published_topics():
    """Keep the RViz2 files in step with the topics and frames."""
    folder = Path(get_package_share_directory('sts_bringup')) / 'rviz'
    for name, prefixes, frame, target in (
            ('view', [''], 'odom', 'base_link'),
            ('compare', ['/left', '/right'], 'world', 'left/base_link')):
        manager = yaml.safe_load((folder / f'{name}.rviz').read_text())['Visualization Manager']
        shown = [display['Topic']['Value'] for display in manager['Displays']
                 if display['Class'] == 'rviz_default_plugins/MarkerArray']
        assert shown == [prefix + MARKERS for prefix in prefixes]
        assert manager['Global Options']['Fixed Frame'] == frame
        assert manager['Views']['Current']['Target Frame'] == target
        assert manager['Views']['Current']['Near Clip Distance'] >= 1


def test_schedule(recordings):
    """Count from the first odometry and keep the order of one moment."""
    messages = read(str(recordings[1]))
    plan = schedule(messages)
    assert [item[0] for item in plan[:3]] == [0, 0, 0]
    assert [item[2] for item in plan[:3]] == list(TOPICS[:3])
    assert plan == sorted(plan, key=lambda item: item[:2])
    assert plan[-1][0] == (COUNT - 1) * PERIOD_NS
    messages[TOPICS[1]].clear()
    with pytest.raises(ValueError, match=TOPICS[1]):
        schedule(messages)
