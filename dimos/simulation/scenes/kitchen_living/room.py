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

"""A kitchen/living room with movable totes and sorting objects."""

from pydantic import Field

from dimos.robot.assets.model import UsdModel
from dimos.sim2.scene import SimScene, SimSceneConfig, SpawnMounts, scene_usd
from dimos.utils.data import LfsPath

SCENE = LfsPath("kitchen_living_usd/apartment.usda")


class KitchenLivingConfig(SimSceneConfig):
    usd: UsdModel = Field(default_factory=lambda: scene_usd(SCENE))


class KitchenLiving(SimScene):
    """Apartment with floor spawns and four independent, stackable totes."""

    config: KitchenLivingConfig
    mounts = SpawnMounts(SCENE)
