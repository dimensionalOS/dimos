# Copyright 2026 Dimensional Inc.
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

from dataclasses import replace

from pydantic import ValidationError
import pytest

from dimos.navigation.embodiment.go2 import GO2
from dimos.navigation.trajectory_follower.native import TrajectoryFollowerNativeConfig


def test_the_stop_radius_is_how_far_the_body_coasts_from_its_walk_floor() -> None:
    laggy = replace(GO2, walk_dead_time=(0.4, 0.4, 0.2), walk_time_constant=(0.4, 0.4, 0.3))
    config = TrajectoryFollowerNativeConfig(embodiment=laggy, min_walk_speed=0.2)
    assert config.stop_radius == pytest.approx(0.2 * 0.4 + 0.2 * 0.4)
    assert TrajectoryFollowerNativeConfig(embodiment=GO2).stop_radius == GO2.precision


def test_a_stop_radius_reaching_the_goal_tolerance_is_refused() -> None:
    laggy = replace(GO2, walk_dead_time=(0.4, 0.4, 0.2), walk_time_constant=(0.4, 0.4, 0.3))
    with pytest.raises(ValidationError, match="goal_tolerance"):
        TrajectoryFollowerNativeConfig(embodiment=laggy, min_walk_speed=0.3)
