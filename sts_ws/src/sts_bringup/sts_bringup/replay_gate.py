# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Let a paused rosbag2 player start once all receivers are ready."""

import sys
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosbag2_interfaces.srv import Resume
from sts_synthetic_source.endpoints import find_problems
from sts_synthetic_source.receivers import parse_receivers, StartRule

SETTLE_S = 1.
ANSWER_S = 5.
RESUME = '/rosbag2_player/resume'


class ReplayGate(Node):
    """Apply the start rule of the synthetic source to a player."""

    def __init__(self):
        """Read the receivers and prepare the order to start."""
        super().__init__('replay_gate')
        fixed = ParameterDescriptor(read_only=True)
        self.declare_parameter('wait_for_subscribers', Parameter.Type.STRING_ARRAY, fixed)
        self._wanted = parse_receivers(self.get_parameter('wait_for_subscribers').value)
        self._timeout_s = self.declare_parameter('wait_timeout_s', 30., fixed).value
        self._rule = StartRule(SETTLE_S, self._timeout_s)
        self._resume = self.create_client(Resume, RESUME)

    def run(self):
        """Wait, give the order, and report whether the player confirmed it."""
        start = None
        while start is None:
            rclpy.spin_once(self, timeout_sec=.05)
            problems = find_problems(self, self._wanted)
            if not self._resume.service_is_ready():
                problems.append(f'{RESUME} (not there)')
            start = self._rule.update(time.monotonic(), problems)
            if problems and self._rule.changed:
                self.get_logger().info(f'Waiting for {", ".join(problems)}')
        if not start:
            self.get_logger().error(f'Replay gate failed: not ready after {self._timeout_s} s: '
                                    f'{", ".join(problems)}')
            return False
        answer = self._resume.call_async(Resume.Request())
        rclpy.spin_until_future_complete(self, answer, timeout_sec=ANSWER_S)
        if not answer.done():
            self.get_logger().error('Replay gate failed: the player did not answer')
            return False
        self.get_logger().info('Started the replay')
        return True


def main(args=None):
    """Return 0 only when the replay was started."""
    rclpy.init(args=args)
    started = False
    try:
        started = ReplayGate().run()
    except (ParameterException, ValueError) as error:
        rclpy.logging.get_logger('replay_gate').error(f'Replay gate failed: {error}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()
    return 0 if started else 1


if __name__ == '__main__':
    sys.exit(main())
