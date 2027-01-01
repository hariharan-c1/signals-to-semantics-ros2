# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Check the ROS-free part of the start rule."""

from typing import NamedTuple

import pytest
from sts_synthetic_source.receivers import parse_receivers, receiver_problem

WANTED = [('/a', 'ego'), ('/a', 'recorder'), ('/b', 'recorder')]


def test_entries_become_pairs():
    """Split topic and node name and accept an empty list."""
    assert parse_receivers(['/a ego', ' /a  recorder ', '/b recorder']) == WANTED
    assert parse_receivers([]) == []


@pytest.mark.parametrize('entry', ['', '/a', 'ego', 'a ego', '/a ego more', '/a /ego', 'ego /a'])
def test_wrong_format_is_named(entry):
    """Refuse an entry that cannot be a topic and a node name."""
    with pytest.raises(ValueError, match='wait_for_subscribers'):
        parse_receivers(['/a ego', entry])


class End(NamedTuple):
    """Describe one end of a connection the way ROS does."""

    node_name: str
    topic_type: str = 'Odometry'
    topic_type_hash: str = 'v1'
    qos_profile: str = 'reliable'


SENDER = End('source')


@pytest.mark.parametrize('senders, receivers, problem', [
    ([SENDER], [End('recorder'), End('ego')], None),
    ([SENDER], [End('recorder')], 'not there'),
    ([SENDER], [], 'not there'),
    ([], [End('ego')], 'topic has no sender'),
    ([SENDER], [End('ego', topic_type='String')], 'other message type or version'),
    ([SENDER], [End('ego', topic_type_hash='v2')], 'other message type or version'),
    ([SENDER], [End('ego', qos_profile='other')], 'incompatible QoS'),
    # Somebody else's good connection does not help, but a second own one does.
    ([SENDER], [End('recorder'), End('ego', qos_profile='other')], 'incompatible QoS'),
    ([SENDER], [End('ego', topic_type='String'), End('ego')], None),
    # Every sender counts, because data from any of them could be needed.
    ([SENDER, End('second', qos_profile='other')], [End('ego')], 'incompatible QoS'),
    ([SENDER, End('second', topic_type='String')], [End('ego')], 'other message type or version'),
])
def test_receiver_problem(senders, receivers, problem):
    """Accept a receiver only when it can get the data of every sender."""
    assert receiver_problem('ego', senders, receivers, lambda a, b: a == b) == problem
