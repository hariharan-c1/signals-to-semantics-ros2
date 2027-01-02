# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Describe the processes of a run and how it ends."""

from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch_ros.actions import Node

INPUTS = ('/vehicle/odometry', '/sts/actors/tracked')
OUTPUTS = ('/sts/ego/state', '/sts/events/braking', '/sts/scenario/window')
TOPICS = INPUTS + OUTPUTS
NODE_RECEIVERS = ('/vehicle/odometry ego_state', '/sts/ego/state event_detector',
                  '/sts/ego/state window_manager', '/sts/events/braking window_manager')
# The last samples may still be on their way when the sender ends.
LINGER_S = 1.


def recorded(topics):
    """List the recorder as a receiver of these topics."""
    return [f'{topic} rosbag2_recorder' for topic in topics]


def view_receivers(prefix=''):
    """List the two drawing nodes as receivers of everything that they draw."""
    return [f'{prefix}{TOPICS[0]} odometry_tf',
            *(f'{prefix}{topic} scene_markers' for topic in TOPICS)]


def config(package, name='development'):
    """Find an installed parameter file."""
    return str(Path(get_package_share_directory(package)) / 'config' / f'{name}.yaml')


def scene_names():
    """List the installed scenes."""
    directory = Path(get_package_share_directory('sts_synthetic_source')) / 'config'
    # Cloud storage can leave copies such as "cut_in 2.yaml" in the installed folder.
    return sorted(path.stem for path in directory.glob('*.yaml') if path.stem.isidentifier())


def dated(path):
    """Add the local date and time to a path."""
    return f'{path}-{datetime.now():%Y%m%d-%H%M%S}'


def node(package, executable, log_level, *parameters):
    """Run one of our nodes with a log level of its own."""
    logger = executable.removesuffix('_node')
    return Node(package=package, executable=executable, output='screen',
                parameters=list(parameters),
                arguments=['--ros-args', '--log-level', f'{logger}:={log_level}'])


def m2_nodes(log_level):
    """Run the three M2 nodes."""
    return [
        node('sts_ego_state_cpp', 'ego_state_node', log_level),
        node('sts_event_detector_cpp', 'event_detector_node', log_level,
             config('sts_event_detector_cpp')),
        node('sts_window_manager_cpp', 'window_manager_node', log_level,
             config('sts_window_manager_cpp'))]


def recorder(output):
    """Record the inputs and outputs of a run. An existing folder is refused."""
    return ExecuteProcess(
        name='recorder', output='screen',
        cmd=['ros2', 'bag', 'record', '--storage', 'mcap', '--disable-keyboard-controls',
             '--output', output, '--topics', *TOPICS])


def player(recording, rate):
    """Prepare the recorded inputs, and wait for the order to start."""
    return ExecuteProcess(
        name='player', output='screen',
        cmd=['ros2', 'bag', 'play', recording, '--start-paused', '--disable-keyboard-controls',
             '--rate', rate, '--wait-for-all-acked', '2000', '--topics', *INPUTS])


def end_with(main, others, helpers=(), savers=()):
    """
    End the run after its main process, and report a failure through the exit code.

    The main process ends the run. The others must live at least as long. A helper may end
    earlier. A saver must also stop without an error, because its file could be damaged.
    Without this, "ros2 launch" returns 0 in all cases.
    """
    run = {'state': 'running'}

    def fail(event, problem):
        # Stopping the run ends all other processes, so only the first cause is reported.
        def raise_error(_):
            raise RuntimeError(f'{event.process_name} {problem} '
                               f'with exit code {event.returncode}')

        if run['state'] == 'stopped':
            return None
        run['state'] = 'stopped'
        return [OpaqueFunction(function=raise_error)]

    def main_ended(event, _):
        if event.returncode or run['state'] != 'running':
            return fail(event, 'failed')
        run['state'] = 'complete'
        return [TimerAction(period=LINGER_S, actions=[
            EmitEvent(event=Shutdown(reason='the run is complete'))])]

    def other_ended(event, _):
        if run['state'] == 'running':
            return fail(event, 'ended too early')
        if run['state'] == 'stopped' or not event.returncode:
            return None
        if event.action in savers:
            return fail(event, 'failed while stopping')
        return [LogInfo(msg=f'WARNING: {event.process_name} did not stop cleanly '
                            f'(exit code {event.returncode}). The run itself is complete.')]

    def helper_ended(event, _):
        # Stopping a helper after the end of the run is no failure.
        running = run['state'] == 'running'
        return fail(event, 'failed') if event.returncode and running else None

    def shut_down(*_):
        # Somebody stopped the run from outside, for example with Ctrl+C.
        if run['state'] == 'running':
            run['state'] = 'stopped'

    watched = [(main, main_ended), *((other, other_ended) for other in others),
               *((helper, helper_ended) for helper in helpers)]
    return [RegisterEventHandler(OnShutdown(on_shutdown=shut_down)),
            *(RegisterEventHandler(OnProcessExit(target_action=process, on_exit=action))
              for process, action in watched)]
