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

"""The environments sim2 ships: scene files under sim2/environments (or the data bucket) for a simulated world to be built on."""

from pathlib import Path

from dimos.packages.sim2.protocols.scene import Environment
from dimos.utils.data import LfsPath

_FILES = Path(__file__).parents[1] / "environments"

# A small logistics room, for tests and quick runs: one spawn point, `go2`, its root body's height above the floor.
LOGISTICS = Environment(_FILES / "logistics" / "logistics.usda")

# DimSim's 6 m room, what a dimsim world is built on when a blueprint names no other: a table, a crate to push, and one spawn point, `go2`.
DIMSIM_ROOM = Environment(_FILES / "dimsim_room" / "room.usda")

# Office 555 (offices, a workshop, a kitchen, meeting rooms; spawn spots `ground_*`, `upper_*`, `main`, `left`, `right`, `*_on_*`), one archive in the data bucket fetched when first read.
# main is known before the scene is fetched: a blueprint that only might run here (m20's sim mode) imports without it.
OFFICE_555 = Environment(
    LfsPath("9c3b99a59493ea0053b4963bef2f62a2/office_555_usd/scene.usda"), "office_555/spawns/main"
)

# The loop dimpi5 walked around a block with a Livox Mid-360 (lite_recorder, 2026-12-18, 1.4 km; Point-LIO, loop-closed by GSC and the Map Editor) as primitives, coarse to fine: its ground as 26 sloped slabs, and the N biggest things standing on it (up to 3 m) as boxes and cylinders, N = 0, 10, 100 or 1000; one archive in the data bucket. Spawn points `robot` at the walk's start and `walker_0`..`walker_3` along it, each with room for a person.
DIMPI5_LOOP = {
    shapes: Environment(
        LfsPath(f"e1d8a14a7fa4c514830ad496041393b1/dimpi5_loop_shapes/shapes_{shapes}/scene.usda"),
        "dimpi5_loop/spawns/robot",
        *(f"dimpi5_loop/spawns/walker_{n}" for n in range(4)),
    )
    for shapes in (0, 10, 100, 1000)
}

# The same loop as modelled objects placed where the walk saw them (sidewalk, road and grass pieces, wall panels of each kind, vehicles, dumpsters, benches, bins, bollards, ...: YOLOE segmentation of its camera frames laid on its map), its models referenced from assets/ beside it; one archive in the data bucket, the same spawn points.
DIMPI5_LOOP_MODELS = Environment(
    LfsPath("711196fd664b54353d33775d6894b841/dimpi5_loop_models/scene.usda"),
    "dimpi5_loop/spawns/robot",
    *(f"dimpi5_loop/spawns/walker_{n}" for n in range(4)),
)
