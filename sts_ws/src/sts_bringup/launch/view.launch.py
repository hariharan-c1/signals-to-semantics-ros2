# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Show the live topics, one recording, or two recordings side by side in RViz2."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sts_bringup.graph import config, end_with, TOPICS

MARKERS = '/sts/visualization/markers'
# Far enough apart for the texts beside each road. The cars drive towards the viewer, so
# that the whole past stays visible. The left side of the screen is then at negative y.
BESIDE_M = {'left': '-16.0', 'right': '16.0'}


def painters(side, title):
    """Run the transform and the drawing for one road."""
    prefix = f'/{side}' if side else ''
    names = {'frame_prefix': f'{side}/' if side else ''}
    shared = {'package': 'sts_visualization_cpp', 'namespace': side, 'output': 'screen',
              'remappings': [(topic, prefix + topic) for topic in (*TOPICS, MARKERS)]}
    settings = config('sts_visualization_cpp')
    return [Node(executable='odometry_tf_node', parameters=[names], **shared),
            Node(executable='scene_markers_node',
                 parameters=[settings, names, {'title': title}], **shared)]


def receivers(side, window):
    """List everybody who must be there before a recording is shown."""
    prefix = f'/{side}' if side else ''
    return [f'{prefix}{TOPICS[0]} odometry_tf',
            *(f'{prefix}{topic} scene_markers' for topic in TOPICS),
            *([f'{prefix}{MARKERS} rviz'] if window else [])]


def start(context):
    """Build the view from the given arguments."""
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    recordings = [argument(name) for name in ('recording', 'compare') if argument(name)]
    if argument('compare') and not argument('recording'):
        raise RuntimeError('compare needs a recording to compare with')
    window = argument('rviz') == 'true'
    sides = list(BESIDE_M) if len(recordings) == 2 else ['']
    # The scene itself never says its name, but the folder of a recording does.
    titles = [Path(recording).name for recording in recordings] or ['']
    others = [process for side, title in zip(sides, titles)
              for process in painters(side, title)]
    if len(sides) == 2:
        others += [Node(
            package='tf2_ros', executable='static_transform_publisher', name=f'place_{side}',
            arguments=['--y', BESIDE_M[side], '--frame-id', 'world',
                       '--child-frame-id', f'{side}/odom']) for side in sides]
    helpers = []
    if recordings:
        helpers.append(Node(
            package='sts_bringup', executable='play_recordings', output='screen', parameters=[{
                'recordings': recordings,
                'prefixes': [f'/{side}' if side else '' for side in sides],
                'wait_for_subscribers': [
                    name for side in sides for name in receivers(side, window)],
                'rate': float(argument('rate')),
                'wait_timeout_s': float(argument('wait_timeout_s'))}]))
    if window:
        layout = 'compare' if len(sides) == 2 else 'view'
        folder = Path(get_package_share_directory('sts_bringup')) / 'rviz'
        main = Node(package='rviz2', executable='rviz2', name='rviz', output='screen',
                    arguments=['-d', str(folder / f'{layout}.rviz')])
    elif helpers:
        main = helpers.pop()
    else:
        main = others.pop()
    return [*end_with(main, others, helpers=helpers), *others, *helpers, main]


def generate_launch_description():
    """Declare the arguments."""
    return LaunchDescription([
        DeclareLaunchArgument('recording', default_value='',
                              description='Folder of a recording. Empty: show the live topics'),
        DeclareLaunchArgument('compare', default_value='',
                              description='Folder of a second recording to show beside it'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Speed of the recording'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false'],
                              description='"false" draws without opening a window'),
        DeclareLaunchArgument('wait_timeout_s', default_value='30.0',
                              description='Time limit for all receivers to be ready'),
        OpaqueFunction(function=start)])
