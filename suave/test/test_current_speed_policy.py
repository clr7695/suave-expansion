# Copyright 2026 KAS Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for current-aware pipeline speed calculations."""

import pytest

from geometry_msgs.msg import Point

from suave.current_speed_policy import optimal_pipeline_velocity


def _point(x, y):
    return Point(x=x, y=y)


def _velocity(start, end, position, current_speed, current_bearing,
              remaining_distance=10.0):
    return optimal_pipeline_velocity(
        start,
        end,
        position,
        current_speed,
        current_bearing,
        cruise_water_speed=0.3,
        min_ground_speed=0.05,
        max_ground_speed=0.75,
        cross_track_gain=0.5,
        max_cross_track_speed=0.3,
        remaining_distance=remaining_distance,
        maximum_deceleration=0.2,
    )


def test_along_current_changes_forward_speed_within_limits():
    start = _point(0.0, 0.0)
    end = _point(10.0, 0.0)
    position = _point(0.0, 0.0)

    with_current = _velocity(start, end, position, 0.4, 90.0)
    against_current = _velocity(start, end, position, 0.4, 270.0)

    assert with_current[0] == pytest.approx(0.7)
    assert against_current[0] == pytest.approx(0.05)


def test_cross_track_correction_is_bounded():
    velocity = _velocity(
        _point(0.0, 0.0),
        _point(10.0, 0.0),
        _point(0.0, 5.0),
        0.0,
        0.0,
    )

    assert velocity[1] == pytest.approx(-0.3)


def test_velocity_tapers_for_waypoint_braking():
    far_velocity = _velocity(
        _point(0.0, 0.0), _point(10.0, 0.0), _point(0.0, 0.0),
        0.0, 90.0, remaining_distance=10.0)
    near_velocity = _velocity(
        _point(0.0, 0.0), _point(10.0, 0.0), _point(9.9, 0.0),
        0.0, 90.0, remaining_distance=0.1)

    assert far_velocity[0] > near_velocity[0] > 0.0
