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

"""The R1 Pro: one blueprint, its mode picked with ``--choice R1ProMode=...``."""

from __future__ import annotations

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_coordinator import _r1pro_coordinator
from dimos.robot.galaxea.r1pro.blueprints.manipulation.r1pro_manipulation import (
    _r1pro_manipulation,
)
from dimos.robot.galaxea.r1pro.blueprints.manipulation.r1pro_planar_preview import (
    _r1pro_planar_preview,
)
from dimos.robot.galaxea.r1pro.blueprints.navigation.r1pro_nav import _r1pro_nav

r1pro = autoconnect(
    ChoiceAtom(
        name="R1ProMode",
        default="basic",
        choices={
            # the connection, head and wrist cameras, and the Mid-360 into Point-LIO, driven from the viewer
            "basic": _r1pro_coordinator,
            # adds head depth, a ray-traced 3D map and the MLS planner (click a goal)
            "nav": _r1pro_nav,
            # upper-body planning on the robot (experimental)
            "manipulation": _r1pro_manipulation,
            # whole-body planning on mock hardware (no robot needed)
            "planar-preview": _r1pro_planar_preview,
        },
    )
)
