# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Start the normal scene with one receiver that does not exist."""

from launch import LaunchDescription
from sts_bringup.graph import config, end_with, m2_nodes, node, NODE_RECEIVERS, recorder


def generate_launch_description():
    """Add a misspelled name to the start list."""
    others = [*m2_nodes('info'), recorder('recording')]
    source = node('sts_synthetic_source', 'synthetic_source_node', 'info',
                  config('sts_synthetic_source', 'cut_in'), {
                      'wait_for_subscribers': [*NODE_RECEIVERS, '/vehicle/odometry ego_sate'],
                      'wait_timeout_s': 3.})
    return LaunchDescription([*end_with(source, others), *others, source])
