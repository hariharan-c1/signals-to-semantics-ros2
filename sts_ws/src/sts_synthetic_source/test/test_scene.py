# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Check the ROS-free motion against separately derived numbers."""

from dataclasses import replace
import math
from pathlib import Path

import pytest
from scene_reference import COUNT, reference, SCENES
from sts_synthetic_source.scene import PERIOD_NS, Scene
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def settings(name):
    """Read one scene file."""
    return yaml.safe_load((CONFIG / f'{name}.yaml').read_text())[
        'synthetic_source']['ros__parameters']


def close(actual, expected):
    """Compare within the approved tolerance."""
    return math.isclose(actual, expected, rel_tol=0, abs_tol=1e-9)


@pytest.mark.parametrize('t, speed, gap, sideways', [
    (0., 15., 25., 3.5), (2.5, 15., 17.5, 3.5), (4., 15., 13., 1.75),
    (5.2, 12., 11.2, .02996), (5.5, 11.25, 11.3125, 0.), (5.6, 11., 11.4, 0.),
    (12., 11., 17.8, 0.)])
def test_lesson_table(t, speed, gap, sideways):
    """Reproduce the approved table for the cut-in."""
    scene = Scene(**settings('cut_in'))
    actor = scene.actor(t)
    assert close(scene.ego(t).speed_mps, speed)
    assert close(actor.x_m - 3.75 - 2.25, gap)
    assert abs(actor.y_m - sideways) < 1e-5


@pytest.mark.parametrize('name', SCENES)
def test_every_sample(name):
    """Match the independent definition at every published time."""
    scene = Scene(**settings(name))
    assert scene.sample_count == COUNT
    for index in range(COUNT):
        t = index * PERIOD_NS / 1e9
        ego, actor = scene.ego(t), scene.actor(t)
        actual = (*ego, actor.x_m, actor.y_m, actor.vy_mps)
        for value, expected in zip(actual, reference(name, index), strict=True):
            assert close(value, expected), (name, index)
        assert actor.vx_mps == 12.
        assert close(math.tan(actor.yaw_rad) * 12., actor.vy_mps)


@pytest.mark.parametrize('name', SCENES)
def test_speed_is_the_change_of_position(name):
    """Integrate each speed and recover the change of position."""
    scene = Scene(**settings(name))

    def integral(speed, start, step):
        """Use Boole's rule, which is exact for the polynomials in these scenes."""
        weights = (7, 32, 12, 32, 7)
        return step * sum(w * speed(start + i * step / 4) for i, w in enumerate(weights)) / 90

    for index in range(COUNT - 1):
        a, b = index / 20, (index + 1) / 20
        assert close(scene.ego(b).x_m - scene.ego(a).x_m,
                     integral(lambda t: scene.ego(t).speed_mps, a, .05))
        assert close(scene.actor(b).y_m - scene.actor(a).y_m,
                     integral(lambda t: scene.actor(t).vy_mps, a, .05))


def test_scenes_differ_in_one_setting():
    """Keep each control scene a change of exactly one setting."""
    cut_in, quiet, control = map(settings, ('cut_in', 'quiet_road', 'braking_without_cut_in'))
    assert {k for k in cut_in if cut_in[k] != control[k]} == {'actor_lateral_shift_m'}
    assert {k for k in quiet if quiet[k] != control[k]} == {'ego_brake_decel_mps2'}


@pytest.mark.parametrize('change', [
    {'duration_s': 0.}, {'duration_s': 1.02}, {'duration_s': -1.}, {'duration_s': math.inf},
    {'ego_speed_mps': -1.}, {'ego_speed_mps': math.nan}, {'ego_speed_mps': 3.9},
    {'ego_brake_decel_mps2': -.1}, {'ego_brake_end_s': 4.}, {'ego_brake_start_s': -1.},
    {'actor_speed_mps': -1.}, {'actor_speed_mps': 0.}, {'actor_shift_end_s': 2.5},
    {'actor_shift_start_s': -.1}, {'actor_start_x_m': math.inf}])
def test_impossible_settings(change):
    """Refuse values that no real drive could have and name the setting."""
    with pytest.raises(ValueError, match='|'.join(change) + '|ego_brake|actor_'):
        replace(Scene(**settings('cut_in')), **change)


def test_braking_to_standstill_is_allowed():
    """Accept a full stop, which is the limit of the reversing check."""
    scene = replace(Scene(**settings('cut_in')), ego_speed_mps=4., ego_brake_end_s=5.6)
    assert close(scene.ego(12.).speed_mps, 0.)
