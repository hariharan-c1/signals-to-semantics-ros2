# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Play one synthetic scene through the M2 nodes and record it."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from sts_bringup.graph import (
    config, dated, end_with, m2_nodes, node, NODE_RECEIVERS, recorded, recorder, scene_names,
    TOPICS, view_receivers)


def start(context):
    """Build the run from the given arguments."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    scene, level = argument('scene'), argument('log_level')
    nodes, savers, receivers = m2_nodes(level), [], [*NODE_RECEIVERS]
    if argument('record') == 'true':
        savers.append(recorder(argument('output') or dated(f'recordings/{scene}')))
        receivers += recorded(TOPICS)
    if argument('view') == 'true':
        # The view runs in its own terminal. It would miss the beginning if it joined late.
        receivers += [*view_receivers(), '/tf scene_markers']
    source = node(
        'sts_synthetic_source', 'synthetic_source_node', level,
        config('sts_synthetic_source', scene),
        {'wait_for_subscribers': receivers, 'wait_timeout_s': float(argument('wait_timeout_s'))})
    others = [*nodes, *savers]
    return [*end_with(source, others, savers=savers), *others, source]


def generate_launch_description():
    """Declare the arguments."""
    return LaunchDescription([
        DeclareLaunchArgument('scene', choices=scene_names(), description='Scene to play'),
        DeclareLaunchArgument('record', default_value='true', choices=['true', 'false'],
                              description='Record inputs and outputs'),
        DeclareLaunchArgument('output', default_value='',
                              description='Folder of the recording. '
                                          'Default: recordings/<scene>-<date>-<time>'),
        DeclareLaunchArgument('view', default_value='false', choices=['true', 'false'],
                              description='Start only when "view.launch.py" is ready too'),
        DeclareLaunchArgument('log_level', default_value='info', choices=['debug', 'info'],
                              description='"debug" shows every sample'),
        DeclareLaunchArgument('wait_timeout_s', default_value='30.0',
                              description='Time limit for all receivers to be ready'),
        OpaqueFunction(function=start)])
