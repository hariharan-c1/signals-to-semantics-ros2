# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Require an error and the right cause whenever a run goes wrong."""

import os
from pathlib import Path
import re
import signal

from launch_runner import compare, replay, Run, scene
import pytest
from run_checks import assert_recording
from scene_reference import SCENES
from sts_bringup.compare_recordings import read
from sts_bringup.graph import scene_names


def causes(run):
    """Read the reasons that the launch gave."""
    return re.findall(r'Caught exception in launch.*?: (.*)', run.text)


def kill(executable, when, number=signal.SIGKILL):
    """Stop one process once a text has appeared."""
    done = []

    def during(_, seen, text):
        if not done and when in text:
            pid, = [pid for pid, command in seen.items() if executable in command]
            os.kill(pid, number)
            done.append(pid)
    return during


def test_misspelled_receiver(tmp_path):
    """Fail after the time limit, name the source, and leave a readable recording."""
    run = Run(tmp_path / 'run', [str(Path(__file__).with_name('misspelled.launch.py'))])
    assert run.code == 1
    assert 'not ready after 3.0 s: /vehicle/odometry ego_sate (not there)' in run.text
    cause, = causes(run)
    assert cause.startswith('synthetic_source_node') and 'failed with exit code 1' in cause
    assert not any(read(str(tmp_path / 'run' / 'recording')).values())


@pytest.mark.parametrize('executable', ['event_detector_node', 'bag record'])
def test_killed_process_is_the_named_cause(tmp_path, executable):
    """Blame the killed process and not one that was stopped because of it."""
    run = scene(tmp_path / 'run', 'cut_in', 'output:=recording',
                during=kill(executable, 'Started scene'))
    assert run.code == 1
    cause, = causes(run)
    name = 'recorder' if executable == 'bag record' else executable
    assert cause.startswith(name) and 'ended too early with exit code -9' in cause
    if name != 'recorder':
        messages = read(str(tmp_path / 'run' / 'recording'))
        assert messages['/vehicle/odometry']


def test_recorder_lost_at_the_end(tmp_path):
    """Fail when the scene is complete but its recording was not closed properly."""
    run = scene(tmp_path / 'run', 'quiet_road', 'output:=recording', during=kill(
        'bag record', '[synthetic_source_node-5]: process has finished cleanly'))
    assert run.code == 1
    cause, = causes(run)
    assert cause.startswith('recorder') and 'failed while stopping with exit code -9' in cause


def test_node_that_does_not_stop_is_only_a_warning(tmp_path):
    """Keep a complete run valid when an idle node has to be killed afterwards."""
    run = scene(tmp_path / 'run', 'quiet_road', 'output:=recording', during=kill(
        'event_detector_node', '[synthetic_source_node-5]: process has finished cleanly',
        signal.SIGSTOP))
    assert run.code == 0, run.text
    assert 'WARNING: event_detector_node-2 did not stop cleanly (exit code -9)' in run.text
    assert_recording(tmp_path / 'run' / 'recording', 'quiet_road')


def test_existing_recording_is_kept(tmp_path):
    """Refuse an existing folder and do not touch its content."""
    folder = tmp_path / 'precious'
    folder.mkdir()
    (folder / 'notes.txt').write_text('keep me')
    run = scene(tmp_path / 'run', 'cut_in', f'output:={folder}')
    assert run.code == 1 and 'already exists' in run.text
    cause, = causes(run)
    assert cause.startswith('recorder')
    assert [path.name for path in folder.iterdir()] == ['notes.txt']
    assert (folder / 'notes.txt').read_text() == 'keep me'


def test_missing_recording(tmp_path):
    """Name the player when there is nothing to replay."""
    run = replay(tmp_path / 'run', 'nowhere', 'output:=recording')
    assert run.code == 1
    cause, = causes(run)
    assert cause.startswith('player')
    assert compare('nowhere', str(tmp_path / 'run' / 'recording')).returncode == 1


@pytest.mark.parametrize('arguments', [(), ('scene:=cut_out',)])
def test_wrong_argument(tmp_path, arguments):
    """Refuse a missing or unknown scene before anything starts."""
    run = Run(tmp_path / 'run', ['sts_bringup', 'scene.launch.py'], *arguments)
    assert run.code == 1 and 'process started' not in run.text


def test_copies_are_no_scenes(tmp_path, monkeypatch):
    """Offer exactly the three scenes, also next to leftover copies."""
    assert scene_names() == sorted(SCENES)
    (tmp_path / 'config').mkdir()
    for name in ('cut_in.yaml', 'cut_in 2.yaml', 'notes.txt'):
        (tmp_path / 'config' / name).touch()
    monkeypatch.setattr('sts_bringup.graph.get_package_share_directory', lambda _: tmp_path)
    assert scene_names() == ['cut_in']


def test_interrupt_is_no_failure_of_a_node(tmp_path):
    """End everything after Ctrl+C without blaming a node, and keep the recording readable."""
    done = []

    def interrupt(process, _, text):
        if not done and 'Started scene' in text:
            done.append(process.send_signal(signal.SIGINT))

    run = scene(tmp_path / 'run', 'cut_in', 'output:=recording', during=interrupt)
    assert not causes(run), run.text
    assert read(str(tmp_path / 'run' / 'recording'))['/vehicle/odometry']
