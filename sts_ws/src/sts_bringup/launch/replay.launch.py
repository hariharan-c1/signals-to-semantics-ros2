# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Replay the inputs of a recording into fresh M2 nodes and record the result."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sts_bringup.graph import (
    dated, end_with, m2_nodes, NODE_RECEIVERS, player, recorded, recorder, TOPICS)


def start(context):
    """Build the run from the given arguments."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    recording = argument('recording').rstrip('/')
    save = recorder(argument('output') or dated(f'{recording}-replay'))
    others = [*m2_nodes(argument('log_level')), save]
    play = player(recording, argument('rate'))
    gate = Node(package='sts_bringup', executable='replay_gate', output='screen', parameters=[{
        'wait_for_subscribers': [*NODE_RECEIVERS, *recorded(TOPICS)],
        'wait_timeout_s': float(argument('wait_timeout_s'))}])
    return [*end_with(play, others, helpers=[gate], savers=[save]), *others, play, gate]


def generate_launch_description():
    """Declare the arguments."""
    return LaunchDescription([
        DeclareLaunchArgument('recording', description='Folder of the recording to replay'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Speed of the replay'),
        DeclareLaunchArgument('output', default_value='',
                              description='Folder of the new recording. '
                                          'Default: <recording>-replay-<date>-<time>'),
        DeclareLaunchArgument('log_level', default_value='info', choices=['debug', 'info'],
                              description='"debug" shows every sample'),
        DeclareLaunchArgument('wait_timeout_s', default_value='30.0',
                              description='Time limit for all receivers to be ready'),
        OpaqueFunction(function=start)])
