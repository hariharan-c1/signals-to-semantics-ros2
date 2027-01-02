# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Look up in the ROS graph whether wanted receivers can get their data."""

from rclpy.qos import qos_check_compatible, QoSCompatibility
from sts_synthetic_source.receivers import receiver_problem


def find_problems(node, wanted):
    """List each wanted receiver that cannot get its data yet, with the reason."""
    def qos_matches(sender, receiver):
        # A warning only means that ROS cannot see a policy, such as the queue size.
        return qos_check_compatible(sender, receiver)[0] != QoSCompatibility.ERROR

    problems = []
    for topic, name in wanted:
        problem = receiver_problem(name, node.get_publishers_info_by_topic(topic),
                                   node.get_subscriptions_info_by_topic(topic), qos_matches)
        if problem:
            problems.append(f'{topic} {name} ({problem})')
    return problems
