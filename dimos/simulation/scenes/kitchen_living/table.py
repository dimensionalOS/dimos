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

"""Authored kitchen geometry and legacy fixture import path for recorded episodes."""

from pathlib import Path

from dimos.manipulation.grasping.tote import (
    PICKUP_XY as PICKUP_XY,
    SMALL_SIZE as SMALL_SIZE,
    DeliverySurface as DeliverySurface,
    TableFixture as TableFixture,
    TableObstacle as TableObstacle,
)
from dimos.manipulation.surfaces import WorkSurface

REHEARSAL = Path(__file__).with_name("surveyed_aisle.json")
SAGE_XY = (-1.94, 0.08)  # opposite end of the authored sorting table

# These instances share the hollow collision mesh and base-centred frame.
# An arbitrary box with the same bounding dimensions has no verified rim.
RIMMED_TOTES = {
    "tote_sand": "Sand tote",
    "tote_sage": "Sage tote",
    "tote_stack_lower": "Lower tote",
    "tote_stack_upper": "Upper tote",
}


# Usable patches of the authored collision tops, inset from the lips and
# excluding the sink. Only these sides have space for a standing approach.
TABLE = WorkSurface(
    "Sorting table", (-2.20, -0.26), (-0.44, 0.34), 0.72, ("+x", "-x", "+y"), edge_inset=0.08
)
COUNTER = WorkSurface(
    "Kitchen counter", (-1.64, -0.18), (2.33, 2.85), 0.9125, ("-y",), edge_inset=0.08
)
