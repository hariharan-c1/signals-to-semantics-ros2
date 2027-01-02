# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check when the replay gate lets a player start."""

import json
import random
import time

from nav_msgs.msg import Odometry
import pytest
from rosbag2_interfaces.srv import Resume
from source_harness import listener
from test_window_manager_node_integration import Child, qos


@pytest.fixture
def player(tmp_path, monkeypatch):
    """Play the part of a paused player and start the installed gate."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    domain = random.SystemRandom().randrange(1, 100)
    gates = []
    with listener(domain) as (node, executor):
        node.create_publisher(Odometry, '/vehicle/odometry', qos(10))
        node.resumed_at = []

        def resume(_, response):
            node.resumed_at.append(time.monotonic())
            return response

        def start(receivers, service=True, limit_s=30.):
            if service:
                node.create_service(Resume, '/rosbag2_player/resume', resume)
            gates.append(Child('sts_bringup', 'replay_gate', domain, tmp_path / 'gate.log', [
                '-p', f'wait_for_subscribers:={json.dumps(receivers)}',
                '-p', f'wait_timeout_s:={limit_s}']))
            return gates[-1]

        def spin(condition, timeout=40):
            deadline = time.monotonic() + timeout
            while not condition():
                assert time.monotonic() < deadline, gates[-1].text()
                executor.spin_once(timeout_sec=.01)

        yield node, start, spin
    for gate in gates:
        gate.stop()


def test_waits_for_a_late_node(player):
    """Resume once, a full second after the last receiver is there."""
    node, start, spin = player
    gate = start(['/vehicle/odometry listener'])
    spin(lambda: 'Waiting for /vehicle/odometry listener (not there)' in gate.text())
    begin = time.monotonic()
    spin(lambda: time.monotonic() > begin + 1.5)
    assert not node.resumed_at
    joined = time.monotonic()
    node.create_subscription(Odometry, '/vehicle/odometry', lambda _: None, qos(10))
    spin(lambda: gate.process.poll() is not None)
    assert gate.process.returncode == 0, gate.text()
    assert len(node.resumed_at) == 1 and node.resumed_at[0] - joined >= 1


@pytest.mark.parametrize('receivers, service, reason', [
    (['/vehicle/odometry ego_sate'], True, '/vehicle/odometry ego_sate (not there)'),
    (['/vehicle/odometry listener'], False, '/rosbag2_player/resume (not there)'),
    (['/vehicle/odometry'], True, 'wait_for_subscribers needs')])
def test_fails_with_the_reason(player, receivers, service, reason):
    """Never resume, and name what is missing."""
    node, start, spin = player
    node.create_subscription(Odometry, '/vehicle/odometry', lambda _: None, qos(10))
    gate = start(receivers, service, limit_s=3.)
    spin(lambda: gate.process.poll() is not None)
    assert gate.process.returncode == 1
    assert 'Replay gate failed' in gate.text() and reason in gate.text()
    assert 'Traceback' not in gate.text() and not node.resumed_at
