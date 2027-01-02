# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Play, record, replay and compare every scene with the installed commands."""

from launch_runner import compare, replay, scene
import pytest
from run_checks import assert_nodes, assert_recording
from scene_reference import SCENES


@pytest.mark.parametrize('name', SCENES)
def test_scene_and_replay(tmp_path, name):
    """Give the approved answer live, and the same messages again in fresh nodes."""
    live = scene(tmp_path / 'live', name, 'output:=recording', 'log_level:=debug')
    assert live.code == 0, live.text
    recording = tmp_path / 'live' / 'recording'
    expected = assert_recording(recording, name)
    assert_nodes(live, expected)

    again = replay(tmp_path / 'replay', recording, 'output:=recording', 'log_level:=debug',
                   'rate:=5.0')
    assert again.code == 0, again.text
    assert_nodes(again, expected)
    result = compare(str(recording), str(tmp_path / 'replay' / 'recording'))
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'The runs are equal.' in result.stdout


def test_default_folder_and_no_recording(tmp_path):
    """Store runs below the current directory by default, and play without a recorder."""
    quiet = scene(tmp_path / 'off', 'quiet_road', 'record:=false')
    assert quiet.code == 0 and 'recorder' not in quiet.text
    assert not (tmp_path / 'off' / 'recordings').exists()
    run = scene(tmp_path / 'on', 'quiet_road')
    assert run.code == 0, run.text
    folder, = (tmp_path / 'on' / 'recordings').iterdir()
    assert folder.name.startswith('quiet_road-20')
    assert_recording(folder, 'quiet_road')
