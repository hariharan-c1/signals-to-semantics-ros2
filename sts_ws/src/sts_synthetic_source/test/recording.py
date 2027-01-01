# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Record both source topics with rosbag2 outside the checkout."""

from contextlib import contextmanager
import signal
import subprocess
import sys

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
import rosbag2_py
from sts_interfaces.msg import ActorStateArray
from test_window_manager_node_integration import environment, stamp_ns

TYPES = {'/vehicle/odometry': Odometry, '/sts/actors/tracked': ActorStateArray}


@contextmanager
def recorder(domain, directory):
    """Run the normal rosbag2 recorder and close its file properly."""
    # Calling Python directly keeps the library path that macOS removes from system shells.
    command = [sys.executable, '-c', 'import sys; from ros2cli.cli import main; sys.exit(main())',
               'bag', 'record', '--storage', 'mcap', '--output', str(directory / 'bag'),
               '--topics', *TYPES]
    with (directory / 'recorder.log').open('w') as log:
        process = subprocess.Popen(command, env=environment(domain, directory), stdout=log,
                                   stderr=subprocess.STDOUT)
    try:
        yield process
        assert process.poll() is None, (directory / 'recorder.log').read_text()
        process.send_signal(signal.SIGINT)
        process.wait(timeout=20)
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5)


def recorded_stamps(directory):
    """Read the source stamps of both topics in recorded order."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    stamps = {topic: [] for topic in TYPES}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        stamps[topic].append(stamp_ns(deserialize_message(data, TYPES[topic]).header.stamp))
    return stamps
