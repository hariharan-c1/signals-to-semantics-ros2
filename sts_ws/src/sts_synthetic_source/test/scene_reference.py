# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""State the expected scenes independently of the code under test."""

from fractions import Fraction as F

COUNT = 241
PERIOD_NS = 50_000_000
# Braking and lane change of each scene. The node never publishes these answers.
SCENES = {'cut_in': (True, True), 'quiet_road': (False, False),
          'braking_without_cut_in': (True, False)}


def reference(scene, index):
    """Work out one sample exactly, stepping through each phase of the drive."""
    brakes, shifts = SCENES[scene]
    t = F(index, 20)
    x, speed = 15 * t, F(15)
    if brakes and t > 4:
        speed = max(F(11), 15 - F(5, 2) * (t - 4))
        # While braking, distance is mean speed times time. Then the speed is constant.
        x = 60 + (15 + speed) / 2 * min(t - 4, F(8, 5)) + 11 * max(F(0), t - F(28, 5))
    y, vy = F(7, 2), F(0)
    if shifts and t > F(5, 2):
        u = min(F(1), (t - F(5, 2)) / 3)
        y = F(7, 2) * (1 - 10 * u**3 + 15 * u**4 - 6 * u**5)
        vy = -F(7, 2) * (30 * u**2 - 60 * u**3 + 30 * u**4) / 3
    return tuple(map(float, (x, speed, 31 + 12 * t - x, y, vy)))
