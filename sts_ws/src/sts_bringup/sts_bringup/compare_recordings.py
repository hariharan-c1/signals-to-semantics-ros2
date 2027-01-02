# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Compare every message of two recorded runs."""

import argparse
import sys

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sts_bringup.comparison import differing_field, first_difference
from sts_bringup.graph import INPUTS, TOPICS
from sts_interfaces.msg import ActorStateArray, BrakeEvent, EgoState, ScenarioWindow

TYPES = dict(zip(TOPICS, (Odometry, ActorStateArray, EgoState, BrakeEvent, ScenarioWindow)))


def read(path):
    """Read all messages of the compared topics in recorded order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    messages = {topic: [] for topic in TOPICS}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic in messages:
            messages[topic].append(deserialize_message(data, types[topic]))
    return messages


def compare(first, second):
    """Describe each topic and return the lines and whether all are equal."""
    lines, same = [], True
    for topic in TOPICS:
        a, b = first[topic], second[topic]
        index = first_difference(a, b, lambda x, y: differing_field(x, y) is None)
        if topic in INPUTS and not (a and b):
            problem = 'no input, so there is nothing to compare'
        elif index is None:
            lines.append(f'equal      {topic}: {len(a)} messages')
            continue
        else:
            stamp = (a if index < len(a) else b)[index].header.stamp
            where = f'message {index + 1} at source time {stamp.sec}.{stamp.nanosec:09d}'
            if index < min(len(a), len(b)):
                problem = f'{where}: {differing_field(a[index], b[index])}'
            else:
                problem = f'{where} exists only in the {"first" if len(a) > len(b) else "second"}'
        same = False
        lines.append(f'DIFFERENT  {topic}: {len(a)} and {len(b)} messages, {problem}')
    return lines, same


def main():
    """Print one line for each topic. Return 0 only for equal runs."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('first', help='folder of a recording')
    parser.add_argument('second', help='folder of the recording to compare with it')
    arguments = parser.parse_args()
    try:
        lines, same = compare(read(arguments.first), read(arguments.second))
    except (RuntimeError, ModuleNotFoundError, AttributeError, ValueError) as error:
        print(f'Cannot compare the recordings: {error}', file=sys.stderr)
        return 1
    print('\n'.join(lines))
    print('The runs are equal.' if same else 'The runs are different.')
    return 0 if same else 1


if __name__ == '__main__':
    sys.exit(main())
