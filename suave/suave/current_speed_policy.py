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

"""Calculate bounded pipeline-following velocities from ocean current."""

import math


def clamp(value, minimum, maximum):
    """Return value bounded by minimum and maximum."""
    return max(minimum, min(value, maximum))


def optimal_pipeline_velocity(
        start, end, position, current_speed, current_bearing,
        cruise_water_speed, min_ground_speed, max_ground_speed,
        cross_track_gain, max_cross_track_speed, remaining_distance,
        maximum_deceleration):
    """Calculate a bounded XY velocity for following a pipeline segment."""
    dx = end.x - start.x
    dy = end.y - start.y
    d = math.hypot(dx, dy)

    if d < 1e-5:
        return 0.0, 0.0

    tan_x = dx / d
    tan_y = dy / d
    normal_x = -tan_y
    normal_y = tan_x

    bearing = math.radians(current_bearing % 360.0)
    current_x = current_speed * math.sin(bearing)
    current_y = current_speed * math.cos(bearing)

    current_along = current_x * tan_x + current_y * tan_y

    position_x = position.x - start.x
    position_y = position.y - start.y

    cross_track_error = position_x * normal_x + position_y * normal_y

    ground_speed = clamp(
        cruise_water_speed + current_along,
        min_ground_speed,
        max_ground_speed,
    )
    braking_speed = math.sqrt(
        2.0 * maximum_deceleration * max(0.0, remaining_distance))
    ground_speed = min(ground_speed, braking_speed)
    lateral_speed = clamp(
        -cross_track_gain * cross_track_error,
        -max_cross_track_speed,
        max_cross_track_speed,
    )

    return (
        ground_speed * tan_x + lateral_speed * normal_x,
        ground_speed * tan_y + lateral_speed * normal_y,
    )
