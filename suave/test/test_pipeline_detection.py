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

"""Tests for current-aware pipeline path ordering."""

from geometry_msgs.msg import Pose

from suave.pipeline_detection import _order_path_for_current


def _pose(x):
    pose = Pose()
    pose.position.x = x
    return pose


def test_current_aware_path_selects_endpoint_aligned_with_current():
    path = [_pose(0.0), _pose(1.0), _pose(2.0)]

    ordered = _order_path_for_current(path, 1, 270.0)

    assert [pose.position.x for pose in ordered] == [1.0, 0.0, 1.0, 2.0]


def test_current_aware_path_keeps_existing_order_for_eastward_flow():
    path = [_pose(0.0), _pose(1.0), _pose(2.0)]

    ordered = _order_path_for_current(path, 1, 90.0)

    assert [pose.position.x for pose in ordered] == [
        1.0, 2.0, 2.0, 1.0, 0.0]


def test_current_aware_path_returns_short_or_invalid_path_unchanged():
    path = [_pose(0.0)]

    assert _order_path_for_current(path, 0, 90.0) == path
    assert _order_path_for_current(path, 1, 90.0) == path
