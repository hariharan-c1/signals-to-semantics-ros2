# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Decide without ROS whether a wanted receiver can get the data of its topic."""


def parse_receivers(entries):
    """Split each entry into its topic and the name of the receiving node."""
    receivers = []
    for entry in entries:
        parts = entry.split()
        if len(parts) != 2 or not parts[0].startswith('/') or '/' in parts[1]:
            raise ValueError(
                f'wait_for_subscribers needs "/topic node_name" in each entry, not "{entry}"')
        receivers.append(tuple(parts))
    return receivers


def receiver_problem(node, senders, receivers, qos_matches):
    """
    Say why a node cannot receive from every sender of a topic, or return None.

    ROS connects neither different message types nor incompatible QoS and reports no error
    to the receiver. The type hash also tells two versions of the same message apart.
    """
    own = [receiver for receiver in receivers if receiver.node_name == node]
    if not own:
        return 'not there'
    if not senders:
        return 'topic has no sender'

    def same_type(receiver):
        return all((sender.topic_type, sender.topic_type_hash) ==
                   (receiver.topic_type, receiver.topic_type_hash) for sender in senders)

    typed = [receiver for receiver in own if same_type(receiver)]
    if not typed:
        return 'other message type or version'
    if not any(all(qos_matches(sender.qos_profile, receiver.qos_profile) for sender in senders)
               for receiver in typed):
        return 'incompatible QoS'
    return None


class StartRule:
    """Require that all receivers stay ready for a settling time, within a time limit."""

    def __init__(self, settle_s, timeout_s):
        """Start with nothing known."""
        self._settle_s, self._timeout_s = settle_s, timeout_s
        self._problems = None
        self._since_s = None
        self.changed = False

    def update(self, now_s, problems):
        """Return True to start, False to give up, and None to keep waiting."""
        self.changed = problems != self._problems
        # Both times start again when everyone becomes ready and when somebody leaves.
        if self.changed and not (problems and self._problems):
            self._since_s = now_s
        self._problems = problems
        waited_s = now_s - self._since_s
        if problems:
            return False if waited_s > self._timeout_s else None
        return True if waited_s >= self._settle_s else None
