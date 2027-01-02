# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Show one or two recordings again with their original messages."""

import sys
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sts_bringup.compare_recordings import read, TYPES
from sts_bringup.graph import INPUTS, TOPICS
from sts_synthetic_source.endpoints import find_problems
from sts_synthetic_source.receivers import parse_receivers, StartRule

SETTLE_S = 1.
SECOND_NS = 1_000_000_000


def schedule(messages):
    """Order all messages by source time, counted from the first odometry."""
    def stamp_ns(message):
        return message.header.stamp.sec * SECOND_NS + message.header.stamp.nanosec

    for topic in INPUTS:
        if not messages[topic]:
            raise ValueError(f'the recording has no {topic}')
    start = stamp_ns(messages[INPUTS[0]][0])
    # Messages of one moment keep the order in which the system produced them.
    return sorted(((stamp_ns(message) - start, rank, topic, message)
                   for rank, topic in enumerate(TOPICS) for message in messages[topic]),
                  key=lambda item: item[:2])


class PlayRecordings(Node):
    """Send each recording under its own prefix, all with the same start."""

    def __init__(self):
        """Read everything before the first message is sent."""
        super().__init__('play_recordings')
        fixed = ParameterDescriptor(read_only=True)

        def strings(name):
            self.declare_parameter(name, Parameter.Type.STRING_ARRAY, fixed)
            return self.get_parameter(name).value

        recordings, prefixes = strings('recordings'), strings('prefixes')
        if len(recordings) != len(prefixes):
            raise ValueError('recordings and prefixes need the same number of entries')
        self._wanted = parse_receivers(strings('wait_for_subscribers'))
        self._rate = self.declare_parameter('rate', 1., fixed).value
        self._timeout_s = self.declare_parameter('wait_timeout_s', 30., fixed).value
        if not self._rate > 0:
            raise ValueError('rate must be positive')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=20,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._plan = []
        for recording, prefix in zip(recordings, prefixes):
            publishers = {topic: self.create_publisher(TYPES[topic], prefix + topic, qos)
                          for topic in TOPICS}
            self._plan += [(offset, rank, publishers[topic], message)
                           for offset, rank, topic, message in schedule(read(recording))]
        self._plan.sort(key=lambda item: item[:2])

    def run(self):
        """Wait for all receivers, then send everything at its own time."""
        rule, start = StartRule(SETTLE_S, self._timeout_s), None
        while start is None:
            rclpy.spin_once(self, timeout_sec=.05)
            problems = find_problems(self, self._wanted)
            start = rule.update(time.monotonic(), problems)
            if problems and rule.changed:
                self.get_logger().info(f'Waiting for {", ".join(problems)}')
        if not start:
            self.get_logger().error(f'Playing failed: not ready after {self._timeout_s} s: '
                                    f'{", ".join(problems)}')
            return False
        self.get_logger().info('Started playing')
        begin = time.monotonic()
        for offset, _, publisher, message in self._plan:
            due = begin + offset / SECOND_NS / self._rate
            while (left := due - time.monotonic()) > 0:
                if not rclpy.ok():
                    return False
                time.sleep(min(left, .05))
            publisher.publish(message)
        self.get_logger().info(f'Finished playing messages={len(self._plan)}')
        # Let the last messages arrive before this sender disappears.
        time.sleep(.5)
        return True


def main(args=None):
    """Return 0 only when everything was sent."""
    rclpy.init(args=args)
    finished = False
    try:
        finished = PlayRecordings().run()
    except (ParameterException, ValueError, RuntimeError) as error:
        rclpy.logging.get_logger('play_recordings').error(f'Playing failed: {error}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()
    return 0 if finished else 1


if __name__ == '__main__':
    sys.exit(main())
