# Copyright 2026-2027 Dimensional Inc.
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

from dimos.navigation.embodiment.m20 import M20
from dimos.robot.deeprobotics.m20.constants import (
    BASE_LINK_HEIGHT_M,
    BODY_LENGTH_M,
    BODY_WIDTH_M,
    PLANNING_HEIGHT_M,
)


def test_m20_matches_the_robot_constants() -> None:
    assert (M20.length, M20.width) == (BODY_LENGTH_M, BODY_WIDTH_M)
    assert (M20.height, M20.base_height) == (PLANNING_HEIGHT_M, BASE_LINK_HEIGHT_M)
