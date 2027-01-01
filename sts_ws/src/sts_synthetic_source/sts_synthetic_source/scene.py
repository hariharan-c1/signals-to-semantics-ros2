# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Calculate the motion of a synthetic scene without ROS."""

from dataclasses import dataclass, fields
import math
from typing import NamedTuple

PERIOD_NS = 50_000_000
SECOND_NS = 1_000_000_000

# Length, width and height in metres. The reference point of our own car is the ground
# below its rear axle, and that of the other car is the centre of its box.
ACTOR_SIZE_M = (4.5, 1.8, 1.5)


class EgoMotion(NamedTuple):
    """Position along the road and speed of our own car."""

    x_m: float
    speed_mps: float


class ActorMotion(NamedTuple):
    """Position relative to our car, heading, and velocity over ground."""

    x_m: float
    y_m: float
    yaw_rad: float
    vx_mps: float
    vy_mps: float


@dataclass(frozen=True)
class Scene:
    """Describe one scene on a straight road. Times count from its start."""

    duration_s: float
    ego_speed_mps: float
    ego_brake_start_s: float
    ego_brake_end_s: float
    ego_brake_decel_mps2: float
    actor_start_x_m: float
    actor_start_y_m: float
    actor_speed_mps: float
    actor_shift_start_s: float
    actor_shift_end_s: float
    actor_lateral_shift_m: float

    def __post_init__(self):
        """Reject settings that no real drive could have."""
        for field in fields(self):
            if not math.isfinite(getattr(self, field.name)):
                raise ValueError(f'{field.name} must be finite')
        for name in ('ego_speed_mps', 'ego_brake_decel_mps2', 'actor_speed_mps'):
            if getattr(self, name) < 0:
                raise ValueError(f'{name} must not be negative')
        periods = self.duration_s * SECOND_NS / PERIOD_NS
        if periods < 1 or abs(periods - round(periods)) > 1e-6:
            raise ValueError('duration_s must be a positive multiple of 0.05 s')
        if not 0 <= self.ego_brake_start_s < self.ego_brake_end_s:
            raise ValueError('ego_brake_end_s must be later than ego_brake_start_s, from 0 on')
        if not 0 <= self.actor_shift_start_s < self.actor_shift_end_s:
            raise ValueError('actor_shift_end_s must be later than actor_shift_start_s, from 0 on')
        if self.ego_speed_mps < self.ego_brake_decel_mps2 * (
                self.ego_brake_end_s - self.ego_brake_start_s):
            raise ValueError('ego_brake_decel_mps2 would make the ego vehicle drive backwards')
        if self.actor_lateral_shift_m != 0 and self.actor_speed_mps == 0:
            raise ValueError('actor_lateral_shift_m needs a moving actor')

    @property
    def sample_count(self):
        """Count the samples including both ends of the scene."""
        return round(self.duration_s * SECOND_NS / PERIOD_NS) + 1

    def ego(self, t):
        """Return the motion of our own car at time t in seconds."""
        braked = _clamp(t - self.ego_brake_start_s,
                        self.ego_brake_end_s - self.ego_brake_start_s)
        after = max(0., t - self.ego_brake_end_s)
        lost_speed = self.ego_brake_decel_mps2 * braked
        lost_distance = lost_speed * (braked / 2 + after)
        return EgoMotion(self.ego_speed_mps * t - lost_distance, self.ego_speed_mps - lost_speed)

    def actor(self, t):
        """Return the motion of the other car at time t in seconds."""
        shift_time = self.actor_shift_end_s - self.actor_shift_start_s
        u = _clamp(t - self.actor_shift_start_s, shift_time) / shift_time
        # This curve starts and ends without sideways speed or acceleration.
        progress = u ** 3 * (10 - 15 * u + 6 * u ** 2)
        rate = 30 * u ** 2 * (1 - u) ** 2 / shift_time
        vy = self.actor_lateral_shift_m * rate
        return ActorMotion(
            x_m=self.actor_start_x_m + self.actor_speed_mps * t - self.ego(t).x_m,
            y_m=self.actor_start_y_m + self.actor_lateral_shift_m * progress,
            yaw_rad=math.atan2(vy, self.actor_speed_mps),
            vx_mps=self.actor_speed_mps,
            vy_mps=vy)


def _clamp(value, upper):
    """Limit a value to the range from zero to an upper bound."""
    return min(max(value, 0.), upper)
