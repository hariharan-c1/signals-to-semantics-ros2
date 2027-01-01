# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Pause each M2 node across the end of the brake and require a complete result."""

from measure_scenes import measure, NODES, pause_happened
import pytest


@pytest.mark.parametrize('paused', NODES)
def test_pause_loses_nothing(tmp_path, monkeypatch, paused):
    """Deliver every expected sample and the approved answer in spite of a 2 s pause."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    result = measure(tmp_path / 'run', 'cut_in', paused=paused)
    print(result)
    # The time limits are checked on the reference computer, not on shared CI machines.
    assert result['complete'], result
    assert result['events'] == result['windows'] == 1
    assert pause_happened(result), result
