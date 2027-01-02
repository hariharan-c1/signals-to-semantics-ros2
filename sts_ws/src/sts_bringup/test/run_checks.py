# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check a recorded run against the approved scenes."""

from measure_vehicle_chain import MS
from scene_reference import COUNT, PERIOD_NS, SCENES
from sts_bringup.compare_recordings import read
from sts_bringup.graph import TOPICS
from test_window_manager_node_integration import stamp_ns
from verify_vehicle_chain import read_trace

ODOMETRY, ACTORS, EGO, EVENTS, WINDOWS = TOPICS


def assert_recording(path, scene):
    """Require every expected stamp and the approved event and window."""
    messages = read(str(path))
    start = stamp_ns(messages[ODOMETRY][0].header.stamp)
    expected = [start + index * PERIOD_NS for index in range(COUNT)]
    for topic in (ODOMETRY, ACTORS, EGO):
        assert [stamp_ns(m.header.stamp) for m in messages[topic]] == expected, topic
    brakes = SCENES[scene][0]
    assert len(messages[EVENTS]) == len(messages[WINDOWS]) == brakes
    for event, window in zip(messages[EVENTS], messages[WINDOWS]):
        times = [stamp_ns(stamp) - start for stamp in (
            event.start_time, event.end_time, event.header.stamp,
            window.requested_start_time, window.requested_end_time)]
        assert times == [time * MS for time in (4100, 5700, 5950, 2100, 7700)]
        assert abs(event.velocity_drop_mps - 4.) < 1e-9
        assert window.complete and window.event == event and len(window.ego_states) == 113
    return expected


def assert_nodes(run, expected):
    """Require every expected stamp, also the first, in the log of each M2 node."""
    for executable, word in (('ego_state_node', 'Published'), ('event_detector_node', 'Accepted'),
                             ('window_manager_node', 'Accepted')):
        assert read_trace(run.node_log(executable), f'{word} ego state') == expected, executable
