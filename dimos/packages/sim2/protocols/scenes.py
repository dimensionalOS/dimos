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

"""The scenes sim2 ships, each a SimScene of a scene file under sim2/environments (or the data bucket), and a blueprint of it alone."""

from pathlib import Path

from dimos.packages.sim2.protocols.scene import SimScene
from dimos.utils.data import LfsPath

ENVIRONMENTS = Path(__file__).parents[1] / "environments"

# A small logistics room, for tests and quick runs: one spawn point, `go2`, its root body's height above the floor.
LOGISTICS = ENVIRONMENTS / "logistics" / "logistics.usda"
Logistics = SimScene.of(LOGISTICS, name="Logistics")
logistics = Logistics.blueprint()

# DimSim's 6 m room, what a dimsim world is built on when a blueprint names no other: a table, a crate to push, and one spawn point, `go2`.
DIMSIM_ROOM = ENVIRONMENTS / "dimsim_room" / "room.usda"
DimSimRoom = SimScene.of(DIMSIM_ROOM, name="DimSimRoom")
dim_sim_room = DimSimRoom.blueprint()

# Office 555 (offices, a workshop, a kitchen, meeting rooms; spawn spots `ground_*`, `upper_*`, `main`, `left`, `right`, `*_on_*`), one archive in the data bucket fetched when first read.
OFFICE_555 = LfsPath("9c3b99a59493ea0053b4963bef2f62a2/office_555_usd/scene.usda")
# main is known before the scene is fetched: a blueprint that only might run here (m20's sim mode) imports without it.
Office555 = SimScene.of(OFFICE_555, "office_555/spawns/main", name="Office555")
office555 = Office555.blueprint()
